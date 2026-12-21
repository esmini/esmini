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

#ifndef OPENDRIVE_HH_
#define OPENDRIVE_HH_

#include <cmath>
#include <array>
#include <optional>
#include <string>
#include <map>
#include <vector>
#include <list>
#include <algorithm>
#include <sstream>
#include "pugixml.hpp"
#include "CommonMini.hpp"
#include "logger.hpp"

#define PARAMPOLY3_STEPS 100
#define FRICTION_DEFAULT 1.0
#define FRICTION_MAX     5.0

namespace roadmanager
{
    const char *ReadUserData(pugi::xml_node node, const std::string &code, const std::string &default_value = "");

    /**
            Add offset to a laneId to find a relative landId considering reference lane 0
            @param lane_id Start at this lane id
            @param offset Move this number of lanes, direction based on road t-axis
            @return target lane id
    */
    int GetRelativeLaneId(int lane_id, int offset);

    /**
            Find delta between two lane ids, skipping reference lane 0
            @param from_lane Start counting from this lane id
            @param to_lane Stop counting at this lane
            @return delta between from_lane and to_lane, excl ref lane
    */
    int GetLaneIdDelta(int from_lane, int to_lane);

    class Polynomial
    {
    public:
        Polynomial() : a_(0), b_(0), c_(0), d_(0), p_scale_(1.0)
        {
        }
        Polynomial(double a, double b, double c, double d, double p_scale = 1) : a_(a), b_(b), c_(c), d_(d), p_scale_(p_scale)
        {
        }
        void Set(double a, double b, double c, double d, double p_scale = 1);
        void SetA(double a)
        {
            a_ = a;
        }
        void SetB(double b)
        {
            b_ = b;
        }
        void SetC(double c)
        {
            c_ = c;
        }
        void SetD(double d)
        {
            d_ = d;
        }
        double GetA() const
        {
            return a_;
        }
        double GetB() const
        {
            return b_;
        }
        double GetC() const
        {
            return c_;
        }
        double GetD() const
        {
            return d_;
        }
        double GetPscale() const
        {
            return p_scale_;
        }
        double Evaluate(double p) const;
        double EvaluatePrim(double p) const;
        double EvaluatePrimPrim(double p) const;

    private:
        double a_;
        double b_;
        double c_;
        double d_;
        double p_scale_;
    };

    typedef struct
    {
        double s;
        double x;
        double y;
        double z;
        double h;
        double p;
        double r;
        double nx;  // x coord of normal projected on XY plane
        double ny;  // y coord of normal projected on XY plane
        bool   endpoint;
    } PointStruct;

    class OSIPoints
    {
    public:
        OSIPoints()
        {
        }
        OSIPoints(std::vector<PointStruct> points) : point_(points)
        {
        }
        void Set(std::vector<PointStruct> points)
        {
            point_ = points;
        }
        std::vector<PointStruct> &GetPoints()
        {
            return point_;
        }
        PointStruct &GetPoint(idx_t i);
        double       GetXfromIdx(idx_t i) const;
        double       GetYfromIdx(idx_t i) const;
        double       GetZfromIdx(idx_t i) const;
        unsigned int GetNumOfOSIPoints() const;
        double       GetLength() const;

    private:
        std::vector<PointStruct> point_;
    };
    /**
            function that checks if two sets of osi points has the same start/end
            @return the number of points that are within tolerance (0,1 or 2)
    */
    int CheckOverlapingOSIPoints(OSIPoints *first_set, OSIPoints *second_set, double tolerance);

    class Geometry
    {
    public:
        typedef enum
        {
            GEOMETRY_TYPE_UNKNOWN,
            GEOMETRY_TYPE_LINE,
            GEOMETRY_TYPE_ARC,
            GEOMETRY_TYPE_SPIRAL,
            GEOMETRY_TYPE_POLY3,
            GEOMETRY_TYPE_PARAM_POLY3,
        } GeometryType;

        Geometry() : s_(0.0), x_(0.0), y_(0), hdg_(0), length_(0), type_(GeometryType::GEOMETRY_TYPE_UNKNOWN)
        {
        }
        Geometry(double s, double x, double y, double hdg, double length, GeometryType type)
            : s_(s),
              x_(x),
              y_(y),
              hdg_(hdg),
              length_(length),
              type_(type)
        {
        }
        virtual ~Geometry()
        {
        }

        GeometryType GetType() const
        {
            return type_;
        }
        double GetLength() const
        {
            return length_;
        }
        virtual double GetX() const
        {
            return x_;
        }
        virtual void SetX(double x)
        {
            x_ = x;
        }
        virtual double GetY() const
        {
            return y_;
        }
        virtual void SetY(double y)
        {
            y_ = y;
        }
        virtual double GetHdg() const
        {
            return GetAngleInInterval2PI(hdg_);
        }
        virtual void SetHdg(double hdg)
        {
            hdg_ = hdg;
        }
        double GetS() const
        {
            return s_;
        }
        virtual double EvaluateCurvatureDS(double ds) const = 0;
        virtual void   Print() const;
        virtual void   EvaluateDS(double ds, double *x, double *y, double *h) const;

    protected:
        double       s_;
        double       x_;
        double       y_;
        double       hdg_;
        double       length_;
        GeometryType type_;
    };

    class Line : public Geometry
    {
    public:
        Line()
        {
        }
        Line(double s, double x, double y, double hdg, double length) : Geometry(s, x, y, hdg, length, GEOMETRY_TYPE_LINE)
        {
        }
        ~Line(){};

        void   Print() const;
        void   EvaluateDS(double ds, double *x, double *y, double *h) const;
        double EvaluateCurvatureDS(double ds) const
        {
            (void)ds;
            return 0;
        }
    };

    class Arc : public Geometry
    {
    public:
        Arc() : curvature_(0.0)
        {
        }
        Arc(double s, double x, double y, double hdg, double length, double curvature)
            : Geometry(s, x, y, hdg, length, GEOMETRY_TYPE_ARC),
              curvature_(curvature)
        {
        }
        ~Arc()
        {
        }

        double EvaluateCurvatureDS(double ds) const
        {
            (void)ds;
            return curvature_;
        }
        double GetRadius() const;
        double GetCurvature() const
        {
            return curvature_;
        }
        void Print() const;
        void EvaluateDS(double ds, double *x, double *y, double *h) const;

    private:
        double curvature_;
    };

    class Spiral : public Geometry
    {
    public:
        enum ClothoidType
        {
            CLOTHOID,
            ARC,
            LINE
        };

        Spiral() : clothoid_type_(CLOTHOID)
        {
        }
        Spiral(double s, double x, double y, double hdg, double length, double curv_start, double curv_end);

        double GetCurvStart() const
        {
            return curv_start_;
        }
        double GetCurvEnd() const
        {
            return curv_end_;
        }
        double GetX0() const
        {
            return x0_;
        }
        double GetY0() const
        {
            return y0_;
        }
        double GetH0() const
        {
            return h0_;
        }
        double GetS0() const
        {
            return s0_;
        }
        double GetCDot() const
        {
            return c_dot_;
        }
        void SetX0(double x0)
        {
            x0_ = x0;
        }
        void SetY0(double y0)
        {
            y0_ = y0;
        }
        void SetH0(double h0)
        {
            h0_ = h0;
        }
        void SetS0(double s0)
        {
            s0_ = s0;
        }
        void SetCDot(double c_dot)
        {
            c_dot_ = c_dot;
        }
        void   Print() const;
        void   EvaluateDS(double ds, double *x, double *y, double *h) const;
        double EvaluateCurvatureDS(double ds) const;
        void   SetX(double x) override;
        void   SetY(double y) override;
        void   SetHdg(double h) override;

        ClothoidType clothoid_type_;
        Arc          arc_;
        Line         line_;

    private:
        double curv_start_ = 0.0;
        double curv_end_   = 0.0;
        double c_dot_      = 0.0;
        double x0_         = 0.0;  // 0 if spiral starts with curvature = 0
        double y0_         = 0.0;  // 0 if spiral starts with curvature = 0
        double h0_         = 0.0;  // 0 if spiral starts with curvature = 0
        double s0_         = 0.0;  // 0 if spiral starts with curvature = 0
    };

    class Poly3 : public Geometry
    {
    public:
        Poly3() : umax_(0.0)
        {
        }
        Poly3(double s, double x, double y, double hdg, double length, double a, double b, double c, double d);
        ~Poly3(){};

        void SetUMax(double umax)
        {
            umax_ = umax;
        }
        double GetUMax() const
        {
            return umax_;
        }
        void       Print() const;
        Polynomial GetPoly3() const
        {
            return poly3_;
        }
        void   EvaluateDS(double ds, double *x, double *y, double *h) const;
        double EvaluateCurvatureDS(double ds) const;

        Polynomial poly3_;

    private:
        double umax_;
        void   EvaluateDSLocal(double ds, double &u, double &v) const;
    };

    class ParamPoly3 : public Geometry
    {
    public:
        enum PRangeType
        {
            P_RANGE_UNKNOWN,
            P_RANGE_NORMALIZED,
            P_RANGE_ARC_LENGTH
        };

        ParamPoly3()
        {
        }
        ParamPoly3(double     s,
                   double     x,
                   double     y,
                   double     hdg,
                   double     length,
                   double     aU,
                   double     bU,
                   double     cU,
                   double     dU,
                   double     aV,
                   double     bV,
                   double     cV,
                   double     dV,
                   PRangeType p_range)
            : Geometry(s, x, y, hdg, length, GeometryType::GEOMETRY_TYPE_PARAM_POLY3)
        {
            poly3U_.Set(aU, bU, cU, dU, p_range == PRangeType::P_RANGE_NORMALIZED ? 1.0 / length : 1.0);
            poly3V_.Set(aV, bV, cV, dV, p_range == PRangeType::P_RANGE_NORMALIZED ? 1.0 / length : 1.0);
            calcS2PMap(p_range);
        }
        ~ParamPoly3(){};

        void       Print() const;
        Polynomial GetPoly3U() const
        {
            return poly3U_;
        }
        Polynomial GetPoly3V() const
        {
            return poly3V_;
        }
        void   EvaluateDS(double ds, double *x, double *y, double *h) const;
        double EvaluateCurvatureDS(double ds) const;
        void   calcS2PMap(PRangeType p_range);
        double s2p_map_[PARAMPOLY3_STEPS + 1][2];
        double S2P(double s) const;

        Polynomial poly3U_;
        Polynomial poly3V_;
    };

    class Elevation
    {
    public:
        Elevation() : s_(0.0), length_(0.0)
        {
        }
        Elevation(double s, double a, double b, double c, double d) : s_(s), length_(0)
        {
            poly3_.Set(a, b, c, d);
        }
        ~Elevation(){};

        double GetS() const
        {
            return s_;
        }
        void SetLength(double length)
        {
            length_ = length;
        }
        double GetLength() const
        {
            return length_;
        }
        void Print() const;

        Polynomial poly3_;

    private:
        double s_;
        double length_;
    };

    typedef enum
    {
        NONE        = 0,
        SUCCESSOR   = 1,
        PREDECESSOR = -1
    } LinkType;

    typedef enum
    {
        LAYER_PERMANENT,
        LAYER_TEMPORARY
    } Layer;

    class LaneLink
    {
    public:
        LaneLink(LinkType type, int id) : type_(type), id_(id), layer_(LAYER_PERMANENT)
        {
        }

        LaneLink(LinkType type, int id, Layer layer) : type_(type), id_(id), layer_(layer)
        {
        }

        LinkType GetType() const
        {
            return type_;
        }
        int GetId() const
        {
            return id_;
        }
        Layer GetLayer() const
        {
            return layer_;
        }
        void Print() const;

    private:
        LinkType type_;
        int      id_;
        Layer    layer_;
    };

    class LaneWidth
    {
    public:
        LaneWidth(double s_offset, double a, double b, double c, double d) : s_offset_(s_offset)
        {
            poly3_.Set(a, b, c, d);
        }

        double GetSOffset() const
        {
            return s_offset_;
        }
        void Print() const;

        Polynomial poly3_;

    private:
        double s_offset_;
    };

    class LaneBoundaryOSI
    {
    public:
        LaneBoundaryOSI(id_t gbid) : g_id_(gbid)
        {
        }
        LaneBoundaryOSI()
        {
            SetGlobalId();
        }
        ~LaneBoundaryOSI(){};
        void SetGlobalId();
        id_t GetGlobalId() const
        {
            return g_id_;
        }
        OSIPoints *GetOSIPoints()
        {
            return &osi_points_;
        }
        OSIPoints osi_points_;

    private:
        id_t g_id_;  // Unique ID for OSI
    };

    struct RoadMarkInfo
    {
        idx_t roadmark_idx_;
        idx_t roadmarkline_idx_;
    };

    enum class RoadMarkColor
    {
        UNDEFINED,
        BLACK,
        BLUE,
        GREEN,
        ORANGE,
        RED,
        STANDARD,  // equivalent to white
        VIOLET,
        WHITE,
        YELLOW,
        UNKNOWN,
        COUNT  // number of elements
    };

    SE_Color::Color ODRColor2SEColor(RoadMarkColor color);

    class LaneRoadMarkTypeLine
    {
    public:
        enum RoadMarkTypeLineRule
        {
            NO_PASSING,
            CAUTION,
            NONE
        };

        LaneRoadMarkTypeLine(double               length,
                             double               space,
                             double               t_offset,
                             double               s_offset,
                             RoadMarkTypeLineRule rule,
                             double               width,
                             RoadMarkColor        color = RoadMarkColor::UNDEFINED)
            : length_(length),
              space_(space),
              t_offset_(t_offset),
              s_offset_(s_offset),
              rule_(rule),
              width_(width),
              color_(color)
        {
        }
        ~LaneRoadMarkTypeLine(){};
        double GetSOffset() const
        {
            return s_offset_;
        }
        double GetTOffset() const
        {
            return t_offset_;
        }
        double GetLength() const
        {
            return length_;
        }
        double GetSpace() const
        {
            return space_;
        }
        double GetWidth() const
        {
            return width_;
        }
        OSIPoints *GetOSIPoints()
        {
            return &osi_points_;
        }
        OSIPoints osi_points_;
        void      SetGlobalId();
        id_t      GetGlobalId() const
        {
            return g_id_;
        }
        RoadMarkColor GetColor() const
        {
            return color_;
        }
        void SetRepeat(bool repeat)
        {
            repeat_ = repeat;
        }
        bool GetRepeat() const
        {
            return repeat_;
        }

    private:
        double               length_;
        double               space_;
        double               t_offset_;
        double               s_offset_;
        RoadMarkTypeLineRule rule_;
        double               width_;
        id_t                 g_id_;           // Unique ID for OSI
        RoadMarkColor        color_;          // if set, supersedes setting in <RoadMark>
        bool                 repeat_ = true;  // false for explicit road marks
    };

    class LaneRoadMarkType
    {
    public:
        LaneRoadMarkType(const std::string &name, double width) : name_(name), width_(width)
        {
        }

        void        AddLine(std::shared_ptr<LaneRoadMarkTypeLine> lane_roadMarkTypeLine);
        std::string GetName() const
        {
            return name_;
        }
        double GetWidth() const
        {
            return width_;
        }
        LaneRoadMarkTypeLine *GetLaneRoadMarkTypeLineByIdx(idx_t idx) const;
        unsigned int          GetNumberOfRoadMarkTypeLines() const
        {
            return static_cast<unsigned int>(lane_roadMarkTypeLine_.size());
        }

    private:
        std::string                                        name_;
        double                                             width_;
        std::vector<std::shared_ptr<LaneRoadMarkTypeLine>> lane_roadMarkTypeLine_;
    };

    class LaneRoadMark
    {
    public:
        enum RoadMarkType
        {
            NONE_TYPE     = 1,
            SOLID         = 2,
            BROKEN        = 3,
            SOLID_SOLID   = 4,
            SOLID_BROKEN  = 5,
            BROKEN_SOLID  = 6,
            BROKEN_BROKEN = 7,
            BOTTS_DOTS    = 8,
            GRASS         = 9,
            CURB          = 10,
            EDGE          = 11,
        };

        enum RoadMarkWeight
        {
            STANDARD,
            BOLD
        };

        enum RoadMarkMaterial
        {
            STANDARD_MATERIAL  // only "standard" is available for now
        };

        enum RoadMarkLaneChange
        {
            INCREASE,
            DECREASE,
            BOTH,
            NONE_LANECHANGE
        };

        LaneRoadMark(double             s_offset,
                     RoadMarkType       type,
                     RoadMarkWeight     weight,
                     RoadMarkColor      color,
                     RoadMarkMaterial   material,
                     RoadMarkLaneChange lane_change,
                     double             width,
                     double             height,
                     double             fade = 0.0)
            : s_offset_(s_offset),
              type_(type),
              weight_(weight),
              color_(color),
              material_(material),
              lane_change_(lane_change),
              width_(width),
              height_(height),
              fade_(fade)
        {
        }

        void AddType(std::shared_ptr<LaneRoadMarkType> lane_roadMarkType);

        double GetSOffset() const
        {
            return s_offset_;
        }
        double GetWidth() const
        {
            return width_;
        }
        double GetHeight() const
        {
            return height_;
        }
        RoadMarkType GetType() const
        {
            return type_;
        }
        RoadMarkWeight GetWeight() const
        {
            return weight_;
        }
        RoadMarkColor GetColor() const
        {
            return color_;
        }
        RoadMarkMaterial GetMaterial() const
        {
            return material_;
        }
        RoadMarkLaneChange GetLaneChange() const
        {
            return lane_change_;
        }
        double GetFade() const
        {
            return fade_;
        }

        unsigned int GetNumberOfRoadMarkTypes() const
        {
            return static_cast<unsigned int>(lane_roadMarkType_.size());
        }
        LaneRoadMarkType *GetLaneRoadMarkTypeByIdx(unsigned int idx) const;

        static RoadMarkColor ParseColor(pugi::xml_node node);
        static std::string   RoadMarkColor2Str(RoadMarkColor color);
        static std::string   RoadMarkType2Str(RoadMarkType type);  // return given type as string
        std::string          Type2Str() const;                     // return type as string

    private:
        double                                         s_offset_;
        RoadMarkType                                   type_;
        RoadMarkWeight                                 weight_;
        RoadMarkColor                                  color_;
        RoadMarkMaterial                               material_;
        RoadMarkLaneChange                             lane_change_;
        double                                         width_;
        double                                         height_;
        double                                         fade_;
        std::vector<std::shared_ptr<LaneRoadMarkType>> lane_roadMarkType_;
    };

    class LaneOffset
    {
    public:
        LaneOffset() : s_(0.0), length_(0.0), layer_(LAYER_PERMANENT)
        {
        }
        LaneOffset(double s, double a, double b, double c, double d, Layer layer = LAYER_PERMANENT) : s_(s), length_(0.0), layer_(layer)
        {
            polynomial_.Set(a, b, c, d);
        }
        ~LaneOffset()
        {
        }

        void Set(double s, double a, double b, double c, double d)
        {
            s_ = s;
            polynomial_.Set(a, b, c, d);
        }
        void SetLength(double length)
        {
            length_ = length;
        }
        double GetS() const
        {
            return s_;
        }
        Polynomial GetPolynomial() const
        {
            return polynomial_;
        }
        double GetLength() const
        {
            return length_;
        }
        Layer GetLayer() const
        {
            return layer_;
        }
        double GetLaneOffset(double s) const;
        double GetLaneOffsetPrim(double s) const;
        void   Print() const;

    private:
        Polynomial polynomial_;
        double     s_;
        double     length_;
        Layer      layer_;
    };

    class Lane
    {
    public:
        enum LanePosition
        {
            LANE_POS_CENTER,
            LANE_POS_LEFT,
            LANE_POS_RIGHT
        };

        typedef struct
        {
            double s_offset;
            double friction;
        } Material;

        typedef enum : int
        {
            LANE_TYPE_NONE            = (1 << 0),   // 1
            LANE_TYPE_DRIVING         = (1 << 1),   // 2
            LANE_TYPE_STOP            = (1 << 2),   // 4
            LANE_TYPE_SHOULDER        = (1 << 3),   // 8
            LANE_TYPE_BIKING          = (1 << 4),   // 16
            LANE_TYPE_SIDEWALK        = (1 << 5),   // 32
            LANE_TYPE_BORDER          = (1 << 6),   // 64
            LANE_TYPE_RESTRICTED      = (1 << 7),   // 128
            LANE_TYPE_PARKING         = (1 << 8),   // 256
            LANE_TYPE_BIDIRECTIONAL   = (1 << 9),   // 512
            LANE_TYPE_MEDIAN          = (1 << 10),  // 1024
            LANE_TYPE_SPECIAL1        = (1 << 11),  // 2048
            LANE_TYPE_SPECIAL2        = (1 << 12),  // 4096
            LANE_TYPE_SPECIAL3        = (1 << 13),  // 8192
            LANE_TYPE_ROADWORKS       = (1 << 14),  // 16384
            LANE_TYPE_TRAM            = (1 << 15),  // 32768
            LANE_TYPE_RAIL            = (1 << 16),  // 65536
            LANE_TYPE_ENTRY           = (1 << 17),  // 131072
            LANE_TYPE_EXIT            = (1 << 18),  // 262144
            LANE_TYPE_OFF_RAMP        = (1 << 19),  // 524288
            LANE_TYPE_ON_RAMP         = (1 << 20),  // 1048576
            LANE_TYPE_CURB            = (1 << 21),  // 2097152
            LANE_TYPE_CONNECTING_RAMP = (1 << 22),  // 4194304
            LANE_TYPE_BUS             = (1 << 23),  // 8388608
            LANE_TYPE_HOV             = (1 << 24),  // 16777216
            LANE_TYPE_REFERENCE_LINE  = (1 << 0),   // 1
            LANE_TYPE_ANY_DRIVING     = LANE_TYPE_DRIVING | LANE_TYPE_ENTRY | LANE_TYPE_EXIT | LANE_TYPE_OFF_RAMP | LANE_TYPE_ON_RAMP |
                                    LANE_TYPE_CONNECTING_RAMP | LANE_TYPE_BIDIRECTIONAL,  // 6160898
            LANE_TYPE_ANY_ROAD = LANE_TYPE_ANY_DRIVING | LANE_TYPE_RESTRICTED | LANE_TYPE_STOP | LANE_TYPE_SHOULDER | LANE_TYPE_PARKING |
                                 LANE_TYPE_ENTRY | LANE_TYPE_BUS | LANE_TYPE_HOV,  // 31327118
            LANE_TYPE_ANY    = -1,
            LANE_TYPE_TUNNEL = -2
        } LaneType;

        struct LaneHeight
        {
            double s_offset;
            double inner;
            double outer;
        };

        // Construct & Destruct
        Lane()
        {
        }
        Lane(int id, Lane::LaneType type)
        {
            id_   = id;
            type_ = type;
        }
        ~Lane()
        {
            for (size_t i = 0; i < link_.size(); i++)
            {
                delete link_[i];
            }
            link_.clear();

            for (size_t i = 0; i < lane_width_.size(); i++)
            {
                delete lane_width_[i];
            }
            lane_width_.clear();

            for (size_t i = 0; i < lane_roadMark_.size(); i++)
            {
                delete lane_roadMark_[i];
            }
            lane_roadMark_.clear();

            for (size_t i = 0; i < lane_material_.size(); i++)
            {
                delete lane_material_[i];
            }
            lane_material_.clear();

            if (lane_boundary_)
            {
                delete lane_boundary_;
                lane_boundary_ = 0;
            }
        }

        // Base Get Functions
        int GetId() const
        {
            return id_;
        }
        LaneType GetLaneType() const
        {
            return type_;
        }
        id_t GetGlobalId() const
        {
            return g_id_;
        }

        // Add Functions
        void AddLink(LaneLink *lane_link)
        {
            link_.push_back(lane_link);
        }
        void AddLaneWidth(LaneWidth *lane_width);
        void AddLaneHeight(LaneHeight lane_height);
        void AddLaneRoadMark(LaneRoadMark *lane_roadMark);
        void AddLaneMaterial(Lane::Material *lane_material);

        // Get Functions
        unsigned int GetNumberOfRoadMarks() const
        {
            return static_cast<unsigned int>(lane_roadMark_.size());
        }
        unsigned int GetNumberOfLinks() const
        {
            return static_cast<unsigned int>(link_.size());
        }
        unsigned int GetNumberOfLaneWidths() const
        {
            return static_cast<unsigned int>(lane_width_.size());
        }
        unsigned int GetNumberOfMaterials() const
        {
            return static_cast<unsigned int>(lane_material_.size());
        }
        unsigned int GetNumberOfHeights() const
        {
            return static_cast<unsigned int>(lane_height_.size());
        }

        LaneLink               *GetLink(LinkType type) const;
        LaneLink               *GetLink(LinkType type, Layer preferred_layer) const;
        LaneLink               *GetLinkExact(LinkType type, Layer layer) const;
        LaneWidth              *GetWidthByIndex(idx_t index) const;
        LaneWidth              *GetWidthByS(double s) const;
        LaneRoadMark           *GetLaneRoadMarkByIdx(idx_t idx) const;
        Lane::Material         *GetMaterialByIdx(idx_t idx) const;
        Lane::Material         *GetMaterialByS(double s) const;
        double                  GetHeightBySAndOffset(double s, double offset) const;
        const Lane::LaneHeight *GetHeightByIdx(idx_t idx) const;

        RoadMarkInfo GetRoadMarkInfoByS(id_t track_id, int lane_id, double s) const;
        OSIPoints   *GetOSIPoints()
        {
            return &osi_points_;
        }
        std::vector<id_t> GetLineGlobalIds() const;
        LaneBoundaryOSI  *GetLaneBoundary() const
        {
            return lane_boundary_;
        }
        id_t GetLaneBoundaryGlobalId() const;

        // Set Functions
        void SetGlobalId();
        void SetLaneBoundary(LaneBoundaryOSI *lane_boundary);

        // Others
        bool IsType(Lane::LaneType type) const;
        bool IsCenter() const;
        bool IsDriving() const;
        bool IsOSIIntersection() const
        {
            return osiintersection_ != ID_UNDEFINED;
        }
        void SetOSIIntersection(id_t osi_intersection)
        {
            osiintersection_ = osi_intersection;
        }
        id_t GetOSIIntersectionId() const
        {
            return osiintersection_;
        }
        void      Print() const;
        OSIPoints osi_points_;
        void      SetRoadEdge(bool value)
        {
            road_edge_ = value;
        }
        bool IsRoadEdge() const
        {
            return road_edge_;
        }

    private:
        int                           id_              = 0;             // center = 0, left > 0, right < 0
        id_t                          g_id_            = ID_UNDEFINED;  // Unique ID for OSI
        id_t                          osiintersection_ = ID_UNDEFINED;  // flag to see if the lane is part of an osi-lane section or not
        LaneType                      type_            = LaneType::LANE_TYPE_NONE;
        std::vector<LaneLink *>       link_;
        std::vector<LaneWidth *>      lane_width_;
        std::vector<LaneHeight>       lane_height_;
        std::vector<LaneRoadMark *>   lane_roadMark_;
        std::vector<Lane::Material *> lane_material_;
        LaneBoundaryOSI              *lane_boundary_ = nullptr;
        bool                          road_edge_     = false;  // indicates whether this is edge of the paved road (used for OSI ROAD_EDGE)
    };

    class LaneSection
    {
    public:
        LaneSection(double s) : s_(s), length_(0), layer_(LAYER_PERMANENT)
        {
        }

        LaneSection(double s, Layer layer) : s_(s), length_(0), layer_(layer)
        {
        }
        ~LaneSection()
        {
            for (size_t i = 0; i < lane_.size(); i++)
            {
                delete lane_[i];
            }
            lane_.clear();
        }
        void   AddLane(Lane *lane);
        double GetS() const
        {
            return s_;
        }
        Lane  *GetLaneByIdx(idx_t idx) const;
        Lane  *GetLaneById(int id) const;
        int    GetLaneIdByIdx(idx_t idx) const;
        idx_t  GetLaneIdxById(int id) const;
        bool   IsOSILaneById(int id) const;
        id_t   GetLaneGlobalIdByIdx(idx_t idx) const;
        id_t   GetLaneGlobalIdById(int id) const;
        double GetOuterOffset(double s, int lane_id) const;
        double GetInnerOffset(double s, int lane_id) const;
        double GetWidth(double s, int lane_id) const;

        /**
        Get index of closest lane wrt given constraints
        @param s Distance along the road segment
        @param t Distance to road reference line in lateral direction
        @param lane_offset The lane offset for distance s
        @param side -1 = left side, 1 = right side
        @param offset Resulting signed distance to lane center
        @param noZeroWidth If true, lane with zero width are not considered
        @param laneTypeMask The lane type mask
        @return Index of closest lane
        */
        idx_t GetClosestLaneIdx(double  s,
                                double  t,
                                double  laneOffset,
                                int     side,
                                double &offset,
                                bool    noZeroWidth,
                                int     laneTypeMask = Lane::LaneType::LANE_TYPE_ANY_DRIVING) const;

        /**
        Get lateral position of lane center, from road reference lane (lane id=0)
        Example: If lane id 1 is 5 m wide and lane id 2 is 4 m wide, then
                        lane 1 center offset is 5/2 = 2.5 and lane 2 center offset is 5 + 4/2 = 7
        @param s distance along the road segment
        @param lane_id lane specifier, starting from center -1, -2, ... is on the right side, 1, 2... on the left
        @return Lateral position of lane center
        */
        double GetCenterOffset(double s, int lane_id) const;

        double GetTotalLaneWidthPrim(double s, int lane_id, bool center = false) const;

        double GetLength() const
        {
            return length_;
        }
        unsigned int GetNumberOfLanes() const
        {
            return static_cast<unsigned int>(lane_.size());
        }
        unsigned int GetNumberOfDrivingLanes() const;
        unsigned int GetNumberOfDrivingLanesSide(int side) const;
        unsigned int GetNUmberOfLanesRight() const;
        unsigned int GetNUmberOfLanesLeft() const;
        void         SetLength(double length)
        {
            length_ = length;
        }
        int        GetConnectingLaneId(int incoming_lane_id, LinkType link_type, Layer preferred_layer = LAYER_PERMANENT) const;
        double     GetWidthBetweenLanes(int lane_id1, int lane_id2, double s) const;
        double     GetOffsetBetweenLanes(int lane_id1, int lane_id2, double s) const;
        OSIPoints &GetRefLineOSIPoints();
        void       Print() const;

        Layer GetLayer() const
        {
            return layer_;
        }

    private:
        double              s_;
        double              length_;
        Layer               layer_;
        std::vector<Lane *> lane_;
        OSIPoints           osi_points_ref_line_;
    };

    enum ContactPointType
    {
        CONTACT_POINT_UNDEFINED,
        CONTACT_POINT_START,
        CONTACT_POINT_END,
        CONTACT_POINT_JUNCTION,  // No contact point for element type junction
    };

    class RoadLink
    {
    public:
        typedef enum
        {
            ELEMENT_TYPE_UNKNOWN,
            ELEMENT_TYPE_ROAD,
            ELEMENT_TYPE_JUNCTION,
        } ElementType;

        RoadLink()
        {
        }
        RoadLink(LinkType type, ElementType element_type, id_t element_id, ContactPointType contact_point_type)
        {
            type_               = type;
            element_id_         = element_id;
            element_type_       = element_type;
            contact_point_type_ = contact_point_type;
        }
        RoadLink(LinkType type, pugi::xml_node node);
        bool operator==(const RoadLink &rhs) const;

        id_t GetElementId() const
        {
            return element_id_;
        }
        LinkType GetType() const
        {
            return type_;
        }
        RoadLink::ElementType GetElementType() const
        {
            return element_type_;
        }
        ContactPointType GetContactPointType() const
        {
            return contact_point_type_;
        }
        void SetElementId(id_t id)
        {
            element_id_ = id;
        }

        void Print() const;

    private:
        LinkType         type_               = NONE;
        id_t             element_id_         = ID_UNDEFINED;
        ElementType      element_type_       = ELEMENT_TYPE_UNKNOWN;
        ContactPointType contact_point_type_ = CONTACT_POINT_UNDEFINED;
    };

    struct LaneInfo
    {
        idx_t lane_section_idx_;
        int   lane_id_;
    };

    typedef struct
    {
        int fromLane_;
        int toLane_;
    } ValidityRecord;

    class Tunnel
    {
    public:
        enum class Type
        {
            STANDARD,
            UNDERPASS
        };

        Tunnel() = default;

        double          daylight_ = 0.0;  // degree of daylight in the tunnel
        double          length_   = 0.0;
        double          width_    = 0.0;
        id_t            id_       = ID_UNDEFINED;
        double          lighting_ = 0.0;
        std::string     name_;
        double          s_                = 0.0;
        Type            type_             = Type::STANDARD;
        bool            generate_3D_model = true;
        double          transparency_     = 0.0;
        LaneBoundaryOSI boundary_[2];
    };

    class RoadObject
    {
    public:
        enum Orientation
        {
            POSITIVE,
            NEGATIVE,
            NONE,
        };

        virtual ~RoadObject() = default;

        RoadObject() : x_(0.0), y_(0.0), z_(0.0), h_(0.0)
        {
        }
        RoadObject(double x, double y, double z, double h) : x_(x), y_(y), z_(z), h_(h)
        {
        }

        double GetX() const
        {
            return x_;
        }  // X coordinate of sign position
        double GetY() const
        {
            return y_;
        }  // Y coordinate of sign position
        double GetZ() const
        {
            return z_;
        }  // Z coordinate of road level at sign X, Y position
        double GetH() const
        {
            return h_;
        }  // sign yaw rotation including "orientation" (+/-) but excluding h_offset

        std::vector<ValidityRecord> validity_;
        double                      x_;
        double                      y_;
        double                      z_;
        double                      h_;
    };

    enum TrafficLightType : int
    {
        TYPE_1000001 = 0,
        TYPE_1000009_10,
        TYPE_1000011_10,
        TYPE_1000002,
        TYPE_1000009_20,
        TYPE_1000011_20,
        TYPE_1000002_10,
        TYPE_1000009_30,
        TYPE_1000011_30,
        TYPE_1000002_20,
        TYPE_1000010_10,
        TYPE_1000011_40,
        TYPE_1000002_30,
        TYPE_1000010_20,
        TYPE_1000011_50,
        TYPE_1000007,
        TYPE_1000014_10,
        TYPE_1000013,
        TYPE_1000007_10,
        TYPE_1000013_10,
        TYPE_1000007_20,
        TYPE_1000013_20,
        TYPE_1000007_30,
        TYPE_1000013_30,
        TYPE_1000013_40,
        TYPE_1000015,
        TYPE_1000013_50,
        TYPE_1000013_60,
        TYPE_1000013_70,
        TYPE_1000013_80,
        TYPE_1000013_90,
        TYPE_1000013_100,
        TYPE_1000020,
        TYPE_1000008,
        TYPE_1000012,
        TYPE_1000020_10,
        TYPE_1000008_10,
        TYPE_1000012_10,
        TYPE_1000020_20,
        TYPE_1000008_20,
        TYPE_1000012_20,
        TYPE_1000020_30,
        TYPE_1000008_30,
        TYPE_1000012_30,
        TYPE_1000020_40,
        TYPE_1000008_40,
        TYPE_1000012_40,
        TYPE_1000020_50,
        TYPE_1000008_50,
        TYPE_1000012_50,
        TYPE_1000020_60,
        TYPE_1000008_60,
        TYPE_1000012_60,
        TYPE_1000020_70,
        TYPE_1000008_70,
        TYPE_1000012_70,
        TYPE_1000020_80,
        TYPE_1000008_80,
        TYPE_1000012_80,
        TYPE_1000020_90,
        TYPE_1000008_90,
        TYPE_1000012_90,
        TYPE_1000020_100,
        TYPE_1000008_100,
        TYPE_1000012_100,
        TYPE_1000021,
        TYPE_1000022_10,
        TYPE_1000022_20,
        TYPE_1000023,
        TYPE_UNDEFINED
    };

    enum LampIcon : int
    {
        ICON_UNKNOWN                    = 0,
        ICON_OTHER                      = 1,
        ICON_NONE                       = 2,
        ICON_ARROW_STRAIGHT_AHEAD       = 3,
        ICON_ARROW_LEFT                 = 4,
        ICON_ARROW_DIAG_LEFT            = 5,
        ICON_ARROW_STRAIGHT_AHEAD_LEFT  = 6,
        ICON_ARROW_RIGHT                = 7,
        ICON_ARROW_DIAG_RIGHT           = 8,
        ICON_ARROW_STRAIGHT_AHEAD_RIGHT = 9,
        ICON_ARROW_LEFT_RIGHT           = 10,
        ICON_ARROW_DOWN                 = 11,
        ICON_ARROW_DOWN_LEFT            = 12,
        ICON_ARROW_DOWN_RIGHT           = 13,
        ICON_ARROW_CROSS                = 14,
        ICON_PEDESTRIAN                 = 15,
        ICON_WALK                       = 16,
        ICON_DONT_WALK                  = 17,
        ICON_BICYCLE                    = 18,
        ICON_PEDESTRIAN_AND_BICYCLE     = 19,
        ICON_COUNTDOWN_SECONDS          = 20,
        ICON_COUNTDOWN_PERCENT          = 21,
        ICON_TRAM                       = 22,
        ICON_BUS                        = 23,
        ICON_BUS_AND_TRAM               = 24
    };

    enum LampColor
    {
        COLOR_UNKNOWN = 0,
        COLOR_OTHER   = 1,
        COLOR_RED     = 2,
        COLOR_YELLOW  = 3,
        COLOR_GREEN   = 4,
        COLOR_BLUE    = 5,
        COLOR_WHITE   = 6
    };

    struct TrafficLightInfo
    {
        TrafficLightType type;
        size_t           nr_lamps;
        // Listed in vector as up -> down
        std::vector<LampColor> colors;
        std::vector<LampIcon>  icons;
    };

    static const std::unordered_map<std::string, TrafficLightInfo> traffic_light_type_map = {
        {"1000001",
         {TYPE_1000001,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_NONE, LampIcon::ICON_NONE, LampIcon::ICON_NONE}}},
        {"1000011.10",
         {TYPE_1000011_10,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_ARROW_LEFT, LampIcon::ICON_ARROW_LEFT, LampIcon::ICON_ARROW_LEFT}}},
        {"1000011.20",
         {TYPE_1000011_20,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_ARROW_RIGHT, LampIcon::ICON_ARROW_RIGHT, LampIcon::ICON_ARROW_RIGHT}}},
        {"1000011.30",
         {TYPE_1000011_30,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_ARROW_STRAIGHT_AHEAD, LampIcon::ICON_ARROW_STRAIGHT_AHEAD, LampIcon::ICON_ARROW_STRAIGHT_AHEAD}}},
        {"1000011.40",
         {TYPE_1000011_40,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT, LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT, LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT}}},
        {"1000011.50",
         {TYPE_1000011_50,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT, LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT, LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT}}},
        {"1000002.30",
         {TYPE_1000002_30,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_RED, LampColor::COLOR_GREEN},
          {LampIcon::ICON_DONT_WALK, LampIcon::ICON_DONT_WALK, LampIcon::ICON_WALK}}},
        {"1000013.10",
         {TYPE_1000013_10,
          3,
          {LampColor::COLOR_RED, LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN},
          {LampIcon::ICON_BICYCLE, LampIcon::ICON_BICYCLE, LampIcon::ICON_BICYCLE}}},
        {"1000002", {TYPE_1000002, 2, {LampColor::COLOR_RED, LampColor::COLOR_GREEN}, {LampIcon::ICON_DONT_WALK, LampIcon::ICON_WALK}}},
        {"1000009.10", {TYPE_1000009_10, 2, {LampColor::COLOR_RED, LampColor::COLOR_YELLOW}, {LampIcon::ICON_NONE, LampIcon::ICON_NONE}}},
        {"1000009.20", {TYPE_1000009_20, 2, {LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN}, {LampIcon::ICON_NONE, LampIcon::ICON_NONE}}},
        {"1000009.30", {TYPE_1000009_30, 2, {LampColor::COLOR_RED, LampColor::COLOR_GREEN}, {LampIcon::ICON_NONE, LampIcon::ICON_NONE}}},
        {"1000010.10",
         {TYPE_1000010_10, 2, {LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_LEFT, LampIcon::ICON_ARROW_LEFT}}},
        {"1000010.20",
         {TYPE_1000010_20, 2, {LampColor::COLOR_YELLOW, LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_RIGHT, LampIcon::ICON_ARROW_RIGHT}}},
        {"1000007",
         {TYPE_1000007,
          2,
          {LampColor::COLOR_RED, LampColor::COLOR_GREEN},
          {LampIcon::ICON_PEDESTRIAN_AND_BICYCLE, LampIcon::ICON_PEDESTRIAN_AND_BICYCLE}}},
        {"1000013", {TYPE_1000013, 2, {LampColor::COLOR_RED, LampColor::COLOR_GREEN}, {LampIcon::ICON_BICYCLE, LampIcon::ICON_BICYCLE}}},
        {"1000002.10", {TYPE_1000002_10, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_DONT_WALK}}},
        {"1000002.20", {TYPE_1000002_20, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_WALK}}},
        {"1000014.10", {TYPE_1000014_10, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_TRAM}}},
        {"1000007.10", {TYPE_1000007_10, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_PEDESTRIAN_AND_BICYCLE}}},
        {"1000015", {TYPE_1000015, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_PEDESTRIAN_AND_BICYCLE}}},
        {"1000007.20", {TYPE_1000007_20, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_PEDESTRIAN_AND_BICYCLE}}},
        {"1000013.20", {TYPE_1000013_20, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_BICYCLE}}},
        {"1000007.30", {TYPE_1000007_30, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_PEDESTRIAN_AND_BICYCLE}}},
        {"1000013.30", {TYPE_1000013_30, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.40", {TYPE_1000013_40, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.50", {TYPE_1000013_50, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.60", {TYPE_1000013_60, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.70", {TYPE_1000013_70, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.80", {TYPE_1000013_80, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.90", {TYPE_1000013_90, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_BICYCLE}}},
        {"1000013.100", {TYPE_1000013_100, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_BICYCLE}}},
        {"1000020", {TYPE_1000020, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_NONE}}},
        {"1000008", {TYPE_1000008, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_NONE}}},
        {"1000012", {TYPE_1000012, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_NONE}}},
        {"1000020.10", {TYPE_1000020_10, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_LEFT}}},
        {"1000008.10", {TYPE_1000008_10, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_LEFT}}},
        {"1000012.10", {TYPE_1000012_10, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_LEFT}}},
        {"1000020.20", {TYPE_1000020_20, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_RIGHT}}},
        {"1000008.20", {TYPE_1000008_20, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_RIGHT}}},
        {"1000012.20", {TYPE_1000012_20, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_RIGHT}}},
        {"1000020.30", {TYPE_1000020_30, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD}}},
        {"1000008.30", {TYPE_1000008_30, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD}}},
        {"1000012.30", {TYPE_1000012_30, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD}}},
        {"1000020.40", {TYPE_1000020_40, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT}}},
        {"1000008.40", {TYPE_1000008_40, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT}}},
        {"1000012.40", {TYPE_1000012_40, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT}}},
        {"1000020.50", {TYPE_1000020_50, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT}}},
        {"1000008.50", {TYPE_1000008_50, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT}}},
        {"1000012.50", {TYPE_1000012_50, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT}}},
        {"1000020.60", {TYPE_1000020_60, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_DIAG_LEFT}}},
        {"1000008.60", {TYPE_1000008_60, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DIAG_LEFT}}},
        {"1000012.60", {TYPE_1000012_60, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_DIAG_LEFT}}},
        {"1000020.70", {TYPE_1000020_70, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_DIAG_RIGHT}}},
        {"1000008.70", {TYPE_1000008_70, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DIAG_RIGHT}}},
        {"1000012.70", {TYPE_1000012_70, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_DIAG_RIGHT}}},
        {"1000020.80", {TYPE_1000020_80, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_DOWN_LEFT}}},
        {"1000008.80", {TYPE_1000008_80, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DOWN_LEFT}}},
        {"1000012.80", {TYPE_1000012_80, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_DOWN_LEFT}}},
        {"1000020.90", {TYPE_1000020_90, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_DOWN_RIGHT}}},
        {"1000008.90", {TYPE_1000008_90, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DOWN_RIGHT}}},
        {"1000012.90", {TYPE_1000012_90, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_DOWN_RIGHT}}},
        {"1000020.100", {TYPE_1000020_100, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_LEFT_RIGHT}}},
        {"1000008.100", {TYPE_1000008_100, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_LEFT_RIGHT}}},
        {"1000012.100", {TYPE_1000012_100, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_LEFT_RIGHT}}},
        {"1000021", {TYPE_1000021, 1, {LampColor::COLOR_GREEN}, {LampIcon::ICON_ARROW_DOWN}}},
        {"1000022.10", {TYPE_1000022_10, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DIAG_LEFT}}},
        {"1000022.20", {TYPE_1000022_20, 1, {LampColor::COLOR_YELLOW}, {LampIcon::ICON_ARROW_DIAG_RIGHT}}},
        {"1000023", {TYPE_1000023, 1, {LampColor::COLOR_RED}, {LampIcon::ICON_ARROW_CROSS}}}};

    class Position;  // forward declaration
    class Road;      // forward declaration

    class Signal : public RoadObject
    {
    public:
        enum OSIType : int
        {
            TYPE_UNKNOWN                                                          = 0,
            TYPE_OTHER                                                            = 1,
            TYPE_DANGER_SPOT                                                      = 2,
            TYPE_ZEBRA_CROSSING                                                   = 87,
            TYPE_FLIGHT                                                           = 110,
            TYPE_CATTLE                                                           = 200,
            TYPE_HORSE_RIDERS                                                     = 197,
            TYPE_AMPHIBIANS                                                       = 188,
            TYPE_FALLING_ROCKS                                                    = 96,
            TYPE_SNOW_OR_ICE                                                      = 94,
            TYPE_LOOSE_GRAVEL                                                     = 97,
            TYPE_WATERSIDE                                                        = 102,
            TYPE_CLEARANCE                                                        = 210,
            TYPE_MOVABLE_BRIDGE                                                   = 101,
            TYPE_RIGHT_BEFORE_LEFT_NEXT_INTERSECTION                              = 3,
            TYPE_TURN_LEFT                                                        = 4,
            TYPE_TURN_RIGHT                                                       = 5,
            TYPE_DOUBLE_TURN_LEFT                                                 = 6,
            TYPE_DOUBLE_TURN_RIGHT                                                = 7,
            TYPE_HILL_DOWNWARDS                                                   = 8,
            TYPE_HILL_UPWARDS                                                     = 9,
            TYPE_UNEVEN_ROAD                                                      = 93,
            TYPE_ROAD_SLIPPERY_WET_OR_DIRTY                                       = 95,
            TYPE_SIDE_WINDS                                                       = 98,
            TYPE_ROAD_NARROWING                                                   = 10,
            TYPE_ROAD_NARROWING_RIGHT                                             = 12,
            TYPE_ROAD_NARROWING_LEFT                                              = 11,
            TYPE_ROAD_WORKS                                                       = 13,
            TYPE_TRAFFIC_QUEUES                                                   = 100,
            TYPE_TWO_WAY_TRAFFIC                                                  = 14,
            TYPE_ATTENTION_TRAFFIC_LIGHT                                          = 15,
            TYPE_PEDESTRIANS                                                      = 103,
            TYPE_CHILDREN_CROSSING                                                = 106,
            TYPE_CYCLE_ROUTE                                                      = 107,
            TYPE_DEER_CROSSING                                                    = 109,
            TYPE_UNGATED_LEVEL_CROSSING                                           = 144,
            TYPE_LEVEL_CROSSING_MARKER                                            = 112,
            TYPE_RAILWAY_TRAFFIC_PRIORITY                                         = 135,
            TYPE_GIVE_WAY                                                         = 16,
            TYPE_STOP                                                             = 17,
            TYPE_PRIORITY_TO_OPPOSITE_DIRECTION                                   = 18,
            TYPE_PRIORITY_TO_OPPOSITE_DIRECTION_UPSIDE_DOWN                       = 19,
            TYPE_PRESCRIBED_LEFT_TURN                                             = 20,
            TYPE_PRESCRIBED_RIGHT_TURN                                            = 21,
            TYPE_PRESCRIBED_STRAIGHT                                              = 22,
            TYPE_PRESCRIBED_RIGHT_WAY                                             = 24,
            TYPE_PRESCRIBED_LEFT_WAY                                              = 23,
            TYPE_PRESCRIBED_RIGHT_TURN_AND_STRAIGHT                               = 26,
            TYPE_PRESCRIBED_LEFT_TURN_AND_STRAIGHT                                = 25,
            TYPE_PRESCRIBED_LEFT_TURN_AND_RIGHT_TURN                              = 27,
            TYPE_PRESCRIBED_LEFT_TURN_RIGHT_TURN_AND_STRAIGHT                     = 28,
            TYPE_ROUNDABOUT                                                       = 29,
            TYPE_ONEWAY_LEFT                                                      = 30,
            TYPE_ONEWAY_RIGHT                                                     = 31,
            TYPE_PASS_LEFT                                                        = 32,
            TYPE_PASS_RIGHT                                                       = 33,
            TYPE_SIDE_LANE_OPEN_FOR_TRAFFIC                                       = 128,
            TYPE_SIDE_LANE_CLOSED_FOR_TRAFFIC                                     = 129,
            TYPE_SIDE_LANE_CLOSING_FOR_TRAFFIC                                    = 130,
            TYPE_BUS_STOP                                                         = 137,
            TYPE_TAXI_STAND                                                       = 138,
            TYPE_BICYCLES_ONLY                                                    = 145,
            TYPE_HORSE_RIDERS_ONLY                                                = 146,
            TYPE_PEDESTRIANS_ONLY                                                 = 147,
            TYPE_BICYCLES_PEDESTRIANS_SHARED_ONLY                                 = 148,
            TYPE_BICYCLES_PEDESTRIANS_SEPARATED_LEFT_ONLY                         = 149,
            TYPE_BICYCLES_PEDESTRIANS_SEPARATED_RIGHT_ONLY                        = 150,
            TYPE_PEDESTRIAN_ZONE_BEGIN                                            = 151,
            TYPE_PEDESTRIAN_ZONE_END                                              = 152,
            TYPE_BICYCLE_ROAD_BEGIN                                               = 153,
            TYPE_BICYCLE_ROAD_END                                                 = 154,
            TYPE_BUS_LANE                                                         = 34,
            TYPE_BUS_LANE_BEGIN                                                   = 35,
            TYPE_BUS_LANE_END                                                     = 36,
            TYPE_ALL_PROHIBITED                                                   = 37,
            TYPE_MOTORIZED_MULTITRACK_PROHIBITED                                  = 38,
            TYPE_TRUCKS_PROHIBITED                                                = 39,
            TYPE_BICYCLES_PROHIBITED                                              = 40,
            TYPE_MOTORCYCLES_PROHIBITED                                           = 41,
            TYPE_MOPEDS_PROHIBITED                                                = 155,
            TYPE_HORSE_RIDERS_PROHIBITED                                          = 156,
            TYPE_HORSE_CARRIAGES_PROHIBITED                                       = 157,
            TYPE_CATTLE_PROHIBITED                                                = 158,
            TYPE_BUSES_PROHIBITED                                                 = 159,
            TYPE_CARS_PROHIBITED                                                  = 160,
            TYPE_CARS_TRAILERS_PROHIBITED                                         = 161,
            TYPE_TRUCKS_TRAILERS_PROHIBITED                                       = 162,
            TYPE_TRACTORS_PROHIBITED                                              = 163,
            TYPE_PEDESTRIANS_PROHIBITED                                           = 42,
            TYPE_MOTOR_VEHICLES_PROHIBITED                                        = 43,
            TYPE_HAZARDOUS_GOODS_VEHICLES_PROHIBITED                              = 164,
            TYPE_OVER_WEIGHT_VEHICLES_PROHIBITED                                  = 165,
            TYPE_VEHICLES_AXLE_OVER_WEIGHT_PROHIBITED                             = 166,
            TYPE_VEHICLES_EXCESS_WIDTH_PROHIBITED                                 = 167,
            TYPE_VEHICLES_EXCESS_HEIGHT_PROHIBITED                                = 168,
            TYPE_VEHICLES_EXCESS_LENGTH_PROHIBITED                                = 169,
            TYPE_DO_NOT_ENTER                                                     = 44,
            TYPE_SNOW_CHAINS_REQUIRED                                             = 170,
            TYPE_WATER_POLLUTANT_VEHICLES_PROHIBITED                              = 171,
            TYPE_ENVIRONMENTAL_ZONE_BEGIN                                         = 45,
            TYPE_ENVIRONMENTAL_ZONE_END                                           = 46,
            TYPE_NO_U_TURN_LEFT                                                   = 47,
            TYPE_NO_U_TURN_RIGHT                                                  = 48,
            TYPE_PRESCRIBED_U_TURN_LEFT                                           = 49,
            TYPE_PRESCRIBED_U_TURN_RIGHT                                          = 50,
            TYPE_MINIMUM_DISTANCE_FOR_TRUCKS                                      = 51,
            TYPE_SPEED_LIMIT_BEGIN                                                = 52,
            TYPE_SPEED_LIMIT_ZONE_BEGIN                                           = 53,
            TYPE_SPEED_LIMIT_ZONE_END                                             = 54,
            TYPE_MINIMUM_SPEED_BEGIN                                              = 55,
            TYPE_OVERTAKING_BAN_BEGIN                                             = 56,
            TYPE_OVERTAKING_BAN_FOR_TRUCKS_BEGIN                                  = 57,
            TYPE_SPEED_LIMIT_END                                                  = 58,
            TYPE_MINIMUM_SPEED_END                                                = 59,
            TYPE_OVERTAKING_BAN_END                                               = 60,
            TYPE_OVERTAKING_BAN_FOR_TRUCKS_END                                    = 61,
            TYPE_ALL_RESTRICTIONS_END                                             = 62,
            TYPE_NO_STOPPING                                                      = 63,
            TYPE_NO_PARKING                                                       = 64,
            TYPE_NO_PARKING_ZONE_BEGIN                                            = 65,
            TYPE_NO_PARKING_ZONE_END                                              = 66,
            TYPE_RIGHT_OF_WAY_NEXT_INTERSECTION                                   = 67,
            TYPE_RIGHT_OF_WAY_BEGIN                                               = 68,
            TYPE_RIGHT_OF_WAY_END                                                 = 69,
            TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION                                 = 70,
            TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION_UPSIDE_DOWN                     = 71,
            TYPE_TOWN_BEGIN                                                       = 72,
            TYPE_TOWN_END                                                         = 73,
            TYPE_CAR_PARKING                                                      = 74,
            TYPE_CAR_PARKING_ZONE_BEGIN                                           = 75,
            TYPE_CAR_PARKING_ZONE_END                                             = 76,
            TYPE_SIDEWALK_HALF_PARKING_LEFT                                       = 172,
            TYPE_SIDEWALK_HALF_PARKING_RIGHT                                      = 173,
            TYPE_SIDEWALK_PARKING_LEFT                                            = 174,
            TYPE_SIDEWALK_PARKING_RIGHT                                           = 175,
            TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_LEFT                         = 176,
            TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_RIGHT                        = 177,
            TYPE_SIDEWALK_PERPENDICULAR_PARKING_LEFT                              = 178,
            TYPE_SIDEWALK_PERPENDICULAR_PARKING_RIGHT                             = 179,
            TYPE_LIVING_STREET_BEGIN                                              = 77,
            TYPE_LIVING_STREET_END                                                = 78,
            TYPE_TUNNEL                                                           = 79,
            TYPE_EMERGENCY_STOPPING_LEFT                                          = 80,
            TYPE_EMERGENCY_STOPPING_RIGHT                                         = 81,
            TYPE_HIGHWAY_BEGIN                                                    = 82,
            TYPE_HIGHWAY_END                                                      = 83,
            TYPE_EXPRESSWAY_BEGIN                                                 = 84,
            TYPE_EXPRESSWAY_END                                                   = 85,
            TYPE_NAMED_HIGHWAY_EXIT                                               = 183,
            TYPE_NAMED_EXPRESSWAY_EXIT                                            = 184,
            TYPE_NAMED_ROAD_EXIT                                                  = 185,
            TYPE_HIGHWAY_EXIT                                                     = 86,
            TYPE_EXPRESSWAY_EXIT                                                  = 186,
            TYPE_ONEWAY_STREET                                                    = 187,
            TYPE_CROSSING_GUARDS                                                  = 189,
            TYPE_DEADEND                                                          = 190,
            TYPE_DEADEND_EXCLUDING_DESIGNATED_ACTORS                              = 191,
            TYPE_FIRST_AID_STATION                                                = 194,
            TYPE_POLICE_STATION                                                   = 195,
            TYPE_TELEPHONE                                                        = 196,
            TYPE_FILLING_STATION                                                  = 198,
            TYPE_HOTEL                                                            = 201,
            TYPE_INN                                                              = 202,
            TYPE_KIOSK                                                            = 203,
            TYPE_TOILET                                                           = 204,
            TYPE_CHAPEL                                                           = 205,
            TYPE_TOURIST_INFO                                                     = 206,
            TYPE_REPAIR_SERVICE                                                   = 207,
            TYPE_PEDESTRIAN_UNDERPASS                                             = 208,
            TYPE_PEDESTRIAN_BRIDGE                                                = 209,
            TYPE_CAMPER_PLACE                                                     = 213,
            TYPE_ADVISORY_SPEED_LIMIT_BEGIN                                       = 214,
            TYPE_ADVISORY_SPEED_LIMIT_END                                         = 215,
            TYPE_PLACE_NAME                                                       = 216,
            TYPE_TOURIST_ATTRACTION                                               = 217,
            TYPE_TOURIST_ROUTE                                                    = 218,
            TYPE_TOURIST_AREA                                                     = 219,
            TYPE_SHOULDER_NOT_PASSABLE_MOTOR_VEHICLES                             = 220,
            TYPE_SHOULDER_UNSAFE_TRUCKS_TRACTORS                                  = 221,
            TYPE_TOLL_BEGIN                                                       = 222,
            TYPE_TOLL_END                                                         = 223,
            TYPE_TOLL_ROAD                                                        = 224,
            TYPE_CUSTOMS                                                          = 225,
            TYPE_INTERNATIONAL_BORDER_INFO                                        = 226,
            TYPE_STREETLIGHT_RED_BAND                                             = 227,
            TYPE_FEDERAL_HIGHWAY_ROUTE_NUMBER                                     = 228,
            TYPE_HIGHWAY_ROUTE_NUMBER                                             = 229,
            TYPE_HIGHWAY_INTERCHANGE_NUMBER                                       = 230,
            TYPE_EUROPEAN_ROUTE_NUMBER                                            = 231,
            TYPE_FEDERAL_HIGHWAY_DIRECTION_LEFT                                   = 232,
            TYPE_FEDERAL_HIGHWAY_DIRECTION_RIGHT                                  = 233,
            TYPE_PRIMARY_ROAD_DIRECTION_LEFT                                      = 234,
            TYPE_PRIMARY_ROAD_DIRECTION_RIGHT                                     = 235,
            TYPE_SECONDARY_ROAD_DIRECTION_LEFT                                    = 236,
            TYPE_SECONDARY_ROAD_DIRECTION_RIGHT                                   = 237,
            TYPE_DIRECTION_DESIGNATED_ACTORS_LEFT                                 = 238,
            TYPE_DIRECTION_DESIGNATED_ACTORS_RIGHT                                = 239,
            TYPE_ROUTING_DESIGNATED_ACTORS                                        = 240,
            TYPE_DIRECTION_TO_HIGHWAY_LEFT                                        = 143,
            TYPE_DIRECTION_TO_HIGHWAY_RIGHT                                       = 108,
            TYPE_DIRECTION_TO_LOCAL_DESTINATION_LEFT                              = 127,
            TYPE_DIRECTION_TO_LOCAL_DESTINATION_RIGHT                             = 136,
            TYPE_CONSOLIDATED_DIRECTIONS                                          = 118,
            TYPE_STREET_NAME                                                      = 119,
            TYPE_DIRECTION_PREANNOUNCEMENT                                        = 120,
            TYPE_DIRECTION_PREANNOUNCEMENT_LANE_CONFIG                            = 121,
            TYPE_DIRECTION_PREANNOUNCEMENT_HIGHWAY_ENTRIES                        = 122,
            TYPE_HIGHWAY_ANNOUNCEMENT                                             = 123,
            TYPE_OTHER_ROAD_ANNOUNCEMENT                                          = 124,
            TYPE_HIGHWAY_ANNOUNCEMENT_TRUCK_STOP                                  = 125,
            TYPE_HIGHWAY_PREANNOUNCEMENT_DIRECTIONS                               = 126,
            TYPE_POLE_EXIT                                                        = 88,
            TYPE_HIGHWAY_DISTANCE_BOARD                                           = 180,
            TYPE_DETOUR_LEFT                                                      = 181,
            TYPE_DETOUR_RIGHT                                                     = 182,
            TYPE_NUMBERED_DETOUR                                                  = 131,
            TYPE_DETOUR_BEGIN                                                     = 132,
            TYPE_DETOUR_END                                                       = 133,
            TYPE_DETOUR_ROUTING_BOARD                                             = 134,
            TYPE_OPTIONAL_DETOUR                                                  = 111,
            TYPE_OPTIONAL_DETOUR_ROUTING                                          = 199,
            TYPE_ROUTE_RECOMMENDATION                                             = 211,
            TYPE_ROUTE_RECOMMENDATION_END                                         = 212,
            TYPE_ANNOUNCE_LANE_TRANSITION_LEFT                                    = 192,
            TYPE_ANNOUNCE_LANE_TRANSITION_RIGHT                                   = 193,
            TYPE_ANNOUNCE_RIGHT_LANE_END                                          = 90,
            TYPE_ANNOUNCE_LEFT_LANE_END                                           = 89,
            TYPE_ANNOUNCE_RIGHT_LANE_BEGIN                                        = 115,
            TYPE_ANNOUNCE_LEFT_LANE_BEGIN                                         = 116,
            TYPE_ANNOUNCE_LANE_CONSOLIDATION                                      = 117,
            TYPE_DETOUR_CITY_BLOCK                                                = 142,
            TYPE_GATE                                                             = 141,
            TYPE_POLE_WARNING                                                     = 91,
            TYPE_TRAFFIC_CONE                                                     = 140,
            TYPE_MOBILE_LANE_CLOSURE                                              = 139,
            TYPE_REFLECTOR_POST                                                   = 114,
            TYPE_DIRECTIONAL_BOARD_WARNING                                        = 113,
            TYPE_GUIDING_PLATE                                                    = 104,
            TYPE_GUIDING_PLATE_WEDGES                                             = 105,
            TYPE_PARKING_HAZARD                                                   = 99,
            TYPE_TRAFFIC_LIGHT_GREEN_ARROW                                        = 92,
            TrafficSign_MainSign_Classification_Type_INT_MIN_SENTINEL_DO_NOT_USE_ = std::numeric_limits<int32_t>::min(),
            TrafficSign_MainSign_Classification_Type_INT_MAX_SENTINEL_DO_NOT_USE_ = std::numeric_limits<int32_t>::max()
        };

        enum LampMode : int
        {
            MODE_UNKNOWN   = 0,
            MODE_OTHER     = 1,
            MODE_OFF       = 2,
            MODE_CONSTANT  = 3,
            MODE_FLASHING  = 4,
            MODE_COUNTING  = 5,
            MODE_UNDEFINED = 6  // Keep last
        };

        Signal(double             s,
               double             t,
               int                id,
               const std::string &name,
               bool               dynamic,
               Orientation        orientation,
               double             z_offset,
               const std::string &country,
               int                osi_type,
               const std::string &type,
               const std::string &subtype,
               const std::string &value_str,
               const std::string &unit,
               double             height,
               double             width,
               double             depth,  // i.e. length of the bounding box
               const std::string &text,
               double             h_offset,
               double             pitch,
               double             roll,
               double             x,
               double             y,
               double             z,
               double             h);

        std::string GetName() const
        {
            return name_;
        }
        int GetId() const
        {
            return id_;
        }
        id_t GetGlobalId() const
        {
            return g_id_;
        }
        double GetS() const
        {
            return s_;
        }
        double GetT() const
        {
            return t_;
        }
        void SetLength(double length)
        {
            length_ = length;
        }
        double GetLength() const
        {
            return length_;
        }
        double GetHOffset() const
        {
            return h_offset_;
        }
        double GetZOffset() const
        {
            return z_offset_;
        }
        Orientation GetOrientation() const
        {
            return orientation_;
        }
        int GetOSIType() const
        {
            return osi_type_;
        }
        void SetTypeStr(const std::string &type)
        {
            type_ = type;
        }
        std::string GetType() const
        {
            return type_;
        }
        std::string GetSubType() const
        {
            return subtype_;
        }
        std::string GetCountry() const
        {
            return country_;
        }
        double GetHeight() const
        {
            return height_;
        }
        double GetWidth() const
        {
            return width_;
        }
        double GetDepth() const
        {
            return depth_;
        }
        bool IsDynamic() const
        {
            return dynamic_;
        }
        double GetPitch() const
        {
            return pitch_;
        }
        double GetRoll() const
        {
            return roll_;
        }
        double GetValue() const
        {
            return value_;
        }
        std::string GetValueStr() const
        {
            return value_str_;
        }
        std::string GetUnit() const
        {
            return unit_;
        }
        std::string GetText() const
        {
            return text_;
        }
        std::vector<id_t> GetAllValidGlobalLanes() const
        {
            return all_valid_global_lanes_;
        }
        void               SetAllValidLanes(Signal *sig, Road *r);
        static OSIType     GetOSITypeFromString(const std::string &type);
        static std::string GetCombinedTypeSubtypeValueStr(const std::string &type, const std::string &subtype, const std::string &value);
        void               SetGlobalId();
        std::string        GetModel3DFullPath() const
        {
            return model3d_full_path_;
        }
        void SetModel3DFullPath(const std::string &path)
        {
            model3d_full_path_ = path;
        }
        void SetHasOSCAction(bool value)
        {
            has_osc_action_ = value;
        }
        bool GetHasOSCAction() const
        {
            return has_osc_action_;
        }
        std::string GetCombinedType() const
        {
            return combined_type_;
        }
        void SetCombinedType(const std::string &combined_type)
        {
            combined_type_ = combined_type;
        }

    private:
        double                                      s_;
        double                                      t_;
        int                                         id_;
        std::string                                 name_;
        bool                                        dynamic_;
        Orientation                                 orientation_;
        double                                      z_offset_;
        std::string                                 country_;
        int                                         osi_type_;
        std::string                                 type_;
        std::string                                 subtype_;
        std::string                                 combined_type_;
        std::string                                 value_str_;
        std::string                                 unit_;
        double                                      height_;
        double                                      width_;
        double                                      depth_;
        std::string                                 text_;
        double                                      h_offset_;
        double                                      pitch_;
        double                                      roll_;
        double                                      length_ = 0.0;
        double                                      value_  = 0.0;
        static const std::map<std::string, OSIType> types_mapping_;
        std::string                                 model3d_full_path_;
        bool                                        has_osc_action_ = false;
        std::vector<id_t>                           all_valid_global_lanes_;
        id_t                                        g_id_;
    };

    class TrafficLight : public Signal
    {
    public:
        class Lamp
        {
        public:
            Lamp() = default;
            Lamp(id_t id, double x, double y, double z, double width, double height, LampIcon icon, LampColor color)
                : id_(id),
                  x_(x),
                  y_(y),
                  z_(z),
                  width_(width),
                  height_(height),
                  icon_(icon),
                  color_(color),
                  mode_(LampMode::MODE_OFF)
            {
                dirty_  = false;
                broken_ = false;
            }

            // Setters
            void SetId(id_t id)
            {
                id_ = id;
            }
            void SetMode(LampMode mode)
            {
                mode_  = mode;
                dirty_ = true;
            }
            void SetColor(LampColor color)
            {
                color_ = color;
            }
            void SetIcon(LampIcon icon)
            {
                icon_ = icon;
            }

            // Getters
            double GetX() const
            {
                return x_;
            }
            double GetY() const
            {
                return y_;
            }
            double GetZ() const
            {
                return z_;
            }
            double GetHeight() const
            {
                return height_;
            }
            double GetWidth() const
            {
                return width_;
            }
            id_t GetId() const
            {
                return id_;
            }
            LampMode GetMode() const
            {
                return mode_;
            }
            LampIcon GetIcon() const
            {
                return icon_;
            }
            LampColor GetColor() const
            {
                return color_;
            }
            bool IsDirty() const
            {
                return dirty_;
            }
            bool ReadAndConsumeDirtyFlag()
            {
                bool retval = dirty_;
                dirty_      = false;
                return retval;
            }
            bool IsBroken() const
            {
                return broken_;
            }
            void SetIsBroken(bool value)
            {
                broken_ = value;
            }

        private:
            id_t   id_;
            double x_;
            double y_;
            double z_;
            double width_;
            double height_;
            bool   dirty_;  // indicates whether graphics needs to update
            bool   broken_;

            LampIcon  icon_;
            LampColor color_;
            LampMode  mode_;
        };

        TrafficLight(double             s,
                     double             t,
                     int                id,
                     const std::string &name,
                     bool               dynamic,
                     Orientation        orientation,
                     double             z_offset,
                     const std::string &country,
                     int                osi_type,
                     const std::string &type,
                     const std::string &subtype,
                     const std::string &value_str,
                     const std::string &unit,
                     double             height,
                     double             width,
                     double             depth,  // i.e. length of the bounding box
                     const std::string &text,
                     double             h_offset,
                     double             pitch,
                     double             roll,
                     double             x,
                     double             y,
                     double             z,
                     double             h);

        void SetTrafficLightInfo();
        void ResetState();
        void UpdateState(const std::string &state);
        void CheckValidLampModes(const std::string &input) const;

        size_t GetNrLamps() const
        {
            return nr_lamps_;
        }

        Lamp *GetLamp(size_t index)
        {
            return &lamps_.at(index);
        }

        TrafficLightType GetTrafficLightType() const
        {
            return light_type_;
        }

        std::string GetStateString() const
        {
            return state_;
        }

        std::vector<std::string> GetStateVector() const
        {
            return state_vector_;
        }

    private:
        size_t            nr_lamps_;
        std::vector<Lamp> lamps_;
        TrafficLightType  light_type_;

        // State (from OpenSCENARIO)
        std::string                               state_;
        std::vector<std::string>                  state_vector_;
        std::unordered_map<std::string, LampMode> lamp_mode_map_ = {{"unknown", LampMode::MODE_UNKNOWN},
                                                                    {"other", LampMode::MODE_OTHER},
                                                                    {"off", LampMode::MODE_OFF},
                                                                    {"on", LampMode::MODE_CONSTANT},
                                                                    {"flashing", LampMode::MODE_FLASHING},
                                                                    {"counting", LampMode::MODE_COUNTING},
                                                                    {"broken", LampMode::MODE_OTHER}};
    };

    class OutlineCorner
    {
    public:
        virtual void   GetPos(double &x, double &y, double &z)      = 0;
        virtual void   GetPosLocal(double &x, double &y, double &z) = 0;
        virtual double GetHeight()                                  = 0;
        OutlineCorner *GetCorner()
        {
            return this;
        }
        void SetId(id_t id)
        {
            id_ = id;
        }
        id_t GetId() const
        {
            return id_;
        }
        virtual ~OutlineCorner()
        {
        }

        id_t id_ = ID_UNDEFINED;
    };

    class OutlineCornerRoad : public OutlineCorner
    {
    public:
        OutlineCornerRoad(id_t roadId, double s, double t, double dz, double height, double center_s, double center_t, double center_heading);
        void   GetPos(double &x, double &y, double &z) override;
        void   GetPosLocal(double &x, double &y, double &z) override;
        double GetHeight()
        {
            return height_;
        }

        id_t   roadId_;
        double s_, t_, dz_, height_, center_s_, center_t_, center_heading_;
    };

    class OutlineCornerLocal : public OutlineCorner
    {
    public:
        OutlineCornerLocal(id_t roadId, double s, double t, double u, double v, double zLocal, double height, double heading);
        void   GetPos(double &x, double &y, double &z) override;
        void   GetPosLocal(double &x, double &y, double &z) override;
        double GetHeight()
        {
            return height_;
        }

        id_t   roadId_;
        double s_, t_, u_, v_, zLocal_, height_, heading_;
    };

    class Outline
    {
    public:
        typedef enum
        {
            FILL_TYPE_GRASS,
            FILL_TYPE_CONCRETE,
            FILL_TYPE_COBBLE,
            FILL_TYPE_ASPHALT,
            FILL_TYPE_PAVEMENT,
            FILL_TYPE_GRAVEL,
            FILL_TYPE_SOIL,
            FILL_TYPE_UNDEFINED
        } FillType;

        typedef enum
        {
            CONTOUR_TYPE_POLYGON,
            CONTOUR_TYPE_QUAD_STRIP
        } ContourType;

        id_t                         id_       = ID_UNDEFINED;
        FillType                     fillType_ = FILL_TYPE_UNDEFINED;
        bool                         closed_   = false;
        bool                         roof_     = false;
        std::vector<OutlineCorner *> corner_;
        ContourType                  contourType_ = CONTOUR_TYPE_POLYGON;  // controls how the 3D tessellation of the countour should be done

        Outline(id_t id, FillType fillType, bool closed)
            : id_(id),
              fillType_(fillType),
              closed_(closed),
              roof_(closed)  // default put roof on closed outlines
        {
        }

        ~Outline()
        {
            for (size_t i = 0; i < corner_.size(); i++)
                delete (corner_[i]);
            corner_.clear();
        }

        void AddCorner(OutlineCorner *outlineCorner)
        {
            corner_.push_back(outlineCorner);
        }
        OutlineCorner *GetCornerById(id_t id) const
        {
            auto it = std::find_if(corner_.begin(), corner_.end(), [id](OutlineCorner *corner) { return corner->GetId() == id; });

            return (it != corner_.end()) ? *it : nullptr;
        }
        void SetCountourType(ContourType contourType)
        {
            contourType_ = contourType;
        }
        ContourType GetCountourType() const
        {
            return contourType_;
        }
    };

    class ParkingSpace
    {
    public:
        typedef enum
        {
            ACCESS_ALL,
            ACCESS_BUS,
            ACCESS_CAR,
            ACCESS_ELECTRIC,
            ACCESS_HANDICAPPED,
            ACCESS_RESIDENTS,
            ACCESS_TRUCK,
            ACCESS_WOMEN
        } Access;

        ParkingSpace(Access access, std::string restrictions) : access_(access), restrictions_(std::move(restrictions))
        {
        }

        ParkingSpace() : access_(ACCESS_ALL)
        {
        }

        void SetAccess(Access access)
        {
            access_ = access;
        }

        void SetRestrictions(const std::string &restrictions)
        {
            restrictions_ = restrictions;
        }

        Access GetAccess() const
        {
            return access_;
        }

        std::string GetRestrictions() const
        {
            return restrictions_;
        }

    private:
        Access      access_{};
        std::string restrictions_;
    };

    class Material
    {
    public:
        Material() = default;

        double GetFriction() const
        {
            return friction_;
        }

        bool HasFriction() const
        {
            return has_friction_;
        }

        void SetFriction(double friction)
        {
            friction_     = friction;
            has_friction_ = true;
        }

        std::string   surface_;
        double        roughness_     = 1.0;
        RoadMarkColor roadMarkColor_ = RoadMarkColor::WHITE;

    private:
        double friction_     = 1.0;
        bool   has_friction_ = false;
    };

    // OpenDRIVE object marking (ASAM OpenDRIVE 1.8.0, section 13.8).
    // A marking is either attached to one side of the object bounding box (side_ != NONE),
    // or defined along outline edges by referencing outline corner ids (corner_references_).
    class ObjectMarking
    {
    public:
        enum class Side
        {
            NONE,  // no bounding box side; outline cornerReference based
            FRONT,
            REAR,
            LEFT,
            RIGHT
        };

        ObjectMarking() = default;

        bool UsesOutline() const
        {
            return !corner_references_.empty();
        }

        static Side Str2Side(const std::string &str)
        {
            if (str == "front")
                return Side::FRONT;
            else if (str == "rear")
                return Side::REAR;
            else if (str == "left")
                return Side::LEFT;
            else if (str == "right")
                return Side::RIGHT;
            return Side::NONE;
        }

        RoadMarkColor                color_          = RoadMarkColor::WHITE;
        double                       line_length_    = 0.0;  // length of the visible part [m]
        double                       space_length_   = 0.0;  // length of the gap between visible parts [m]
        double                       start_offset_   = 0.0;  // u-offset from start of bounding box side [m]
        double                       stop_offset_    = 0.0;  // u-offset from end of bounding box side [m]
        double                       width_          = 0.1;  // width of the marking [m]
        double                       z_offset_       = 0.0;  // thickness of the marking above the road [m]
        double                       lateral_offset_ = 0.0;  // custom (userData "lateralOffset"): shift marking sideways, left (+) / right (-) [m]
        LaneRoadMark::RoadMarkWeight weight_         = LaneRoadMark::RoadMarkWeight::STANDARD;
        Side                         side_           = Side::NONE;
        std::vector<id_t>            corner_references_;  // referenced outline corner ids (>= 2 when outline based)
    };

    class Repeat
    {
    public:
        double s_;
        double length_;
        double distance_;
        double tStart_;
        double tEnd_;
        double heightStart_;
        double heightEnd_;
        double zOffsetStart_;
        double zOffsetEnd_;
        double widthStart_;
        double widthEnd_;
        double lengthStart_;
        double lengthEnd_;
        double radiusStart_;
        double radiusEnd_;

        Repeat(double s,
               double length,
               double distance,
               double tStart,
               double tEnd,
               double heightStart,
               double heightEnd,
               double zOffsetStart,
               double zOffsetEnd)
            : s_(s),
              length_(length),
              distance_(distance),
              tStart_(tStart),
              tEnd_(tEnd),
              heightStart_(heightStart),
              heightEnd_(heightEnd),
              zOffsetStart_(zOffsetStart),
              zOffsetEnd_(zOffsetEnd),
              widthStart_(0.0),
              widthEnd_(0.0),
              lengthStart_(0.0),
              lengthEnd_(0.0),
              radiusStart_(0.0),
              radiusEnd_(0.0)
        {
        }

        void SetWidthStart(double widthStart)
        {
            widthStart_ = widthStart;
        }
        void SetWidthEnd(double widthEnd)
        {
            widthEnd_ = widthEnd;
        }
        void SetLengthStart(double lengthStart)
        {
            lengthStart_ = lengthStart;
        }
        void SetLengthEnd(double lengthEnd)
        {
            lengthEnd_ = lengthEnd;
        }
        void SetRadiusStart(double radiusStart)
        {
            radiusStart_ = radiusStart;
        }
        void SetRadiusEnd(double radiusEnd)
        {
            radiusEnd_ = radiusEnd;
        }
        void SetHeightStart(double heightStart)
        {
            heightStart_ = heightStart;
        }
        void SeHeightEnd(double heightEnd)
        {
            heightEnd_ = heightEnd;
        }
        double GetS() const
        {
            return s_;
        }
        double GetLength() const
        {
            return length_;
        }
        double GetDistance() const
        {
            return distance_;
        }
        double GetTStart() const
        {
            return tStart_;
        }
        double GetTEnd() const
        {
            return tEnd_;
        }
        double GetHeightStart() const
        {
            return heightStart_;
        }
        double GetHeightEnd() const
        {
            return heightEnd_;
        }
        double GetZOffsetStart() const
        {
            return zOffsetStart_;
        }
        double GetZOffsetEnd() const
        {
            return zOffsetEnd_;
        }
        double GetWidthStart() const
        {
            return widthStart_;
        }
        double GetWidthEnd() const
        {
            return widthEnd_;
        }
        double GetLengthStart() const
        {
            return lengthStart_;
        }
        double GetLengthEnd() const
        {
            return lengthEnd_;
        }
        double GetRadiusStart() const
        {
            return radiusStart_;
        }
        double GetRadiusEnd() const
        {
            return radiusEnd_;
        }

        double GetTAt(double factor) const
        {
            return tStart_ + factor * (tEnd_ - tStart_);
        }
        double GetZOffsetAt(double factor) const
        {
            return zOffsetStart_ + factor * (zOffsetEnd_ - zOffsetStart_);
        }
        double GetLengthAt(double factor) const
        {
            return lengthStart_ + factor * (lengthEnd_ - lengthStart_);
        }
        double GetWidthAt(double factor) const
        {
            return widthStart_ + factor * (widthEnd_ - widthStart_);
        }
        double GetHeightAt(double factor) const
        {
            return heightStart_ + factor * (heightEnd_ - heightStart_);
        }
        double GetHeadingOffset() const
        {
            return atan2(tEnd_ - tStart_, length_);
        }
        void ResolvePosition(Road *road, double offset, Position &position) const;
    };

    // One resolved placement of a road object. A non-repeated object yields a single instance at its
    // own position; a repeated object (<repeat>) yields one instance per copy along the repeat span.
    // The world position (x, y, z), heading (h) and per-instance dimensions are filled in, together
    // with the road s/t of the instance and the outline scale factors (instance dimension relative to
    // the dimension the outline geometry was authored at, i.e. the repeat start or the nominal value).
    // This is the single source of truth shared by the 3D viewer and the OSI reporter so both place
    // repeated objects, outlines and markings identically.
    // A single outline corner resolved for one repeat instance. x/y are in the instance local frame
    // (relative to the instance position and heading); z is world elevation; height is the (scaled)
    // extrusion height of the corner. Computed once in RMObject::GetRepeatInstances and shared by the
    // viewer and the OSI reporter.
    struct ResolvedOutlineCorner
    {
        id_t   id        = ID_UNDEFINED;  // outline corner id (matches OutlineCorner::id_)
        double x         = 0.0;           // instance local x (along instance heading), scaled by the instance size
        double y         = 0.0;           // instance local y (to the left of instance heading), scaled by the instance size
        double z         = 0.0;           // world z (incl. scaled base extrusion offset)
        double height    = 0.0;           // scaled corner extrusion height
        double marking_z = 0.0;           // world z for markings: object floor (no height scaling). x/y are shared with the outline edge.
        double nx        = 0.0;
        double ny        = 0.0;
        double nz        = 1.0;
    };

    struct RepeatInstance
    {
        double s         = 0.0;  // road s of the instance reference
        double t         = 0.0;  // road t of the instance reference
        double z_off     = 0.0;  // z offset applied on top of the road elevation
        double inst_len  = 0.0;  // instance bounding box length
        double inst_wid  = 0.0;  // instance bounding box width
        double inst_hgt  = 0.0;  // instance bounding box height
        double x         = 0.0;  // world x of the instance reference
        double y         = 0.0;  // world y of the instance reference
        double z         = 0.0;  // world z of the instance reference (road elevation + z_off)
        double h         = 0.0;  // world heading of the instance (incl. object heading offset)
        double p         = 0.0;  // world pitch of the instance
        double r         = 0.0;  // world roll of the instance
        double scale_len = 1.0;  // instance length / authored outline length (1.0 when not scaled)
        double scale_wid = 1.0;  // instance width  / authored outline width
        double scale_hgt = 1.0;  // instance height / authored outline height

        // Outline corner positions resolved once for this instance and reused by both the viewer and
        // the OSI reporter. Grouped per outline (outline_corners[outline_index][corner_index]). The x/y
        // are expressed in the instance local frame (relative to the instance position/heading), so the
        // OSI reporter can use them as-is for base_polygon, while the viewer rotates/translates them by
        // the instance pose to obtain world coordinates.
        std::vector<std::vector<ResolvedOutlineCorner>> outline_corners;

        // Look up a resolved corner by its outline corner id (used by markings that reference corners).
        const ResolvedOutlineCorner *FindCorner(id_t id) const
        {
            for (const std::vector<ResolvedOutlineCorner> &group : outline_corners)
            {
                auto it = std::find_if(group.begin(), group.end(), [id](const ResolvedOutlineCorner &corner) { return corner.id == id; });
                if (it != group.end())
                {
                    return &(*it);
                }
            }
            return nullptr;
        }

        // World-space marking centerline, in viewer side order; unknown corner IDs are skipped.
        std::vector<std::array<double, 3>> GetMarkingPoints(const ObjectMarking &marking, std::vector<id_t> *missing_corners = nullptr) const;
    };

    class RMObject : public RoadObject
    {
    public:
        enum class ObjectType
        {
            BARRIER,
            BIKE,
            BUILDING,
            BUS,
            CAR,
            CROSSWALK,
            GANTRY,
            MOTORBIKE,
            NONE,
            OBSTACLE,
            PARKINGSPACE,
            PATCH,
            PEDESTRIAN,
            POLE,
            RAILING,
            ROADMARK,
            SOUNDBARRIER,
            STREETLAMP,
            TRAFFICISLAND,
            TRAILER,
            TRAIN,
            TRAM,
            TREE,
            VAN,
            VEGETATION,
            WIND,
            BRIDGE
        };

        enum class TunnelComponentType
        {
            NO_TUNNEL,
            TUNNEL_WALL,
            TUNNEL_ROOF
        };

        RMObject(double             s,
                 double             t,
                 id_t               id,
                 const std::string &name,
                 Orientation        orientation,
                 double             z_offset,
                 ObjectType         type,
                 const std::string &subtype,
                 double             length,
                 double             height,
                 double             width,
                 double             heading,
                 double             pitch,
                 double             roll,
                 double             x,
                 double             y,
                 double             z,
                 double             h);

        ~RMObject()
        {
            for (size_t i = 0; i < outlines_.size(); i++)
                delete (outlines_[i]);
            outlines_.clear();

            for (size_t i = 0; i < repeats_.size(); i++)
                delete (repeats_[i]);
            repeats_.clear();
        }

        static std::string Type2Str(ObjectType type);
        static ObjectType  Str2Type(const std::string &type);

        std::string GetName() const
        {
            return name_;
        }
        std::string GetTypeStr() const
        {
            return Type2Str(type_);
        }
        ObjectType GetType() const
        {
            return type_;
        }
        std::string GetSubType() const
        {
            return subtype_;
        }
        id_t GetId() const
        {
            return id_;
        }
        id_t GetGlobalId() const
        {
            return g_id_;
        }
        void SetGlobalId()
        {
            g_id_ = GetNewGlobalId();
        }
        double GetS() const
        {
            return s_;
        }
        void SetS(double s)
        {
            s_ = s;
        }
        double GetT() const
        {
            return t_;
        }
        double GetHOffset() const
        {
            return heading_;
        }
        double GetPitch() const
        {
            return pitch_;
        }
        double GetRoll() const
        {
            return roll_;
        }
        void SetPerpToRoad(bool value)
        {
            perp_to_road_ = value;
        }
        bool GetPerpToRoad() const
        {
            return perp_to_road_;
        }
        void   ResolveOrientation(const Position &position, double heading_offset, double &h, double &p, double &r) const;
        double GetZOffset() const
        {
            return z_offset_;
        }
        double GetHeight() const
        {
            return height_;
        }
        double GetLength() const
        {
            return length_;
        }
        double GetWidth() const
        {
            return width_;
        }
        double GetRadius() const
        {
            return radius_;
        }
        void SetHeight(double height)
        {
            height_ = height;
        }
        void SetLength(double length)
        {
            length_ = length;
        }
        void SetWidth(double width)
        {
            width_ = width;
        }
        void SetRadius(double radius)
        {
            radius_ = radius;
        }
        void SetParkingSpace(ParkingSpace parking_space)
        {
            parking_space_ = std::move(parking_space);
        }
        const Material *GetMaterial() const
        {
            return material_ ? &material_.value() : nullptr;
        }
        void SetMaterial(Material material)
        {
            material_ = std::move(material);
        }
        Orientation GetOrientation() const
        {
            return orientation_;
        }
        void AddOutline(Outline *outline)
        {
            outlines_.push_back(outline);
        }
        void AddMarking(const ObjectMarking &marking)
        {
            markings_.push_back(marking);
        }
        unsigned int GetNumberOfMarkings() const
        {
            return static_cast<unsigned int>(markings_.size());
        }
        const ObjectMarking *GetMarking(unsigned int i) const
        {
            return (i < markings_.size()) ? &markings_[i] : nullptr;
        }
        void SetRepeat(Repeat *repeat);
        void AddRepeat(Repeat *repeat)
        {
            repeats_.push_back(repeat);
        };
        Repeat *GetRepeat() const
        {
            return repeat_;
        }

        // Authored outlines with distance zero are repeated end-to-end, not swept.
        bool IsRepeatDiscrete() const
        {
            return repeat_ != nullptr && repeat_->GetLength() > SMALL_NUMBER &&
                   (repeat_->GetDistance() > SMALL_NUMBER ||
                    (!outlines_.empty() && outlines_.front()->GetCountourType() != Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP));
        }

        // Resolve the object into one or more placed instances. For a non-repeated object a single
        // instance at the object's own position is returned. For a repeated object one instance is
        // returned per copy that fits along the repeat span on 'road'. Shared by the viewer and the
        // OSI reporter so repeated objects, outlines and markings are placed identically by both.
        std::vector<RepeatInstance> GetRepeatInstances(Road *road) const;

        unsigned int GetNumberOfOutlines() const
        {
            return static_cast<unsigned int>(outlines_.size());
        }
        unsigned int GetNumberOfRepeats() const
        {
            return static_cast<unsigned int>(repeats_.size());
        }

        Outline *GetOutline(unsigned int i) const
        {
            return (i < outlines_.size()) ? outlines_[i] : 0;
        }
        OutlineCorner *GetOutlineCornerById(id_t id) const
        {
            for (Outline *outline : outlines_)
            {
                OutlineCorner *corner = outline->GetCornerById(id);
                if (corner != nullptr)
                {
                    return corner;
                }
            }
            return nullptr;
        }
        Repeat *GetRepeatByIdx(unsigned int i) const
        {
            return (i < repeats_.size()) ? repeats_[i] : 0;
        }
        ParkingSpace GetParkingSpace() const
        {
            return parking_space_;
        }
        double *GetColor()
        {
            return color_;
        }
        TunnelComponentType GetTunnelComponentType() const
        {
            return tunnel_component_type_;
        }
        void SetTunnelComponentType(const TunnelComponentType tunnel_component_type)
        {
            tunnel_component_type_ = tunnel_component_type;
        }
        std::string GetModel3DFullPath() const
        {
            return model3d_full_path_;
        }
        void SetModel3DFullPath(const std::string &path)
        {
            model3d_full_path_ = path;
        }
        std::string GetTextureFilename() const
        {
            return texture_filename_;
        }
        void SetTextureFilename(const std::string &path)
        {
            texture_filename_ = path;
        }
        double GetTextureScale() const
        {
            return texture_scale_;
        }
        void SetTextureScale(double scale)
        {
            texture_scale_ = scale;
        }
        void SetColorFromHexString(const std::string &color);
        void SetColorFromRGB(const Rgb &rgb)
        {
            color_[0] = rgb.r;
            color_[1] = rgb.g;
            color_[2] = rgb.b;
            color_[3] = 1.0;
        }

    private:
        std::string                name_;
        ObjectType                 type_;
        std::string                subtype_;
        id_t                       id_;
        id_t                       g_id_;
        double                     s_;
        double                     t_;
        double                     z_offset_;
        Orientation                orientation_;
        double                     length_;
        double                     height_;
        double                     width_;
        double                     radius_ = 0.0;  // optional radius (ASAM OpenDRIVE 13.8): if > 0 the object is a cylinder
        double                     heading_;
        double                     pitch_;
        double                     roll_;
        bool                       perp_to_road_ = false;
        std::vector<Outline *>     outlines_;
        Repeat                    *repeat_ = nullptr;
        std::vector<Repeat *>      repeats_;
        ParkingSpace               parking_space_;
        std::optional<Material>    material_;
        std::vector<ObjectMarking> markings_;
        double                     color_[4]              = {0.0, 0.0, 0.0, 0.0};
        TunnelComponentType        tunnel_component_type_ = TunnelComponentType::NO_TUNNEL;
        std::string                model3d_full_path_;
        std::string                texture_filename_;
        double                     texture_scale_ = 1.0;
    };

    enum class SpeedUnit
    {
        UNDEFINED,
        KMH,
        MS,
        MPH
    };

    class Road
    {
    public:
        enum class RoadType
        {
            ROADTYPE_UNKNOWN,
            ROADTYPE_RURAL,
            ROADTYPE_MOTORWAY,
            ROADTYPE_TOWN,
            ROADTYPE_LOWSPEED,
            ROADTYPE_PEDESTRIAN,
            ROADTYPE_BICYCLE,
            ROADTYPE_TOWNARTERIAL,
            ROADTYPE_TOWNCOLLECTOR,
            ROADTYPE_TOWNEXPRESSWAY,
            ROADTYPE_TOWNLOCAL,
            ROADTYPE_TOWNPLAYSTREET,
            ROADTYPE_TOWNPRIVATE
        };

        struct RoadTypeEntry
        {
            RoadType  road_type_;
            double    speed_ = 0;  // m/s
            SpeedUnit unit_;       // Originally specified unit
        };

        enum class RoadRule
        {
            RIGHT_HAND_TRAFFIC,
            LEFT_HAND_TRAFFIC,
        };

        Road(id_t id, const std::string &id_str, const std::string &name, RoadRule rule = RoadRule::RIGHT_HAND_TRAFFIC)
            : id_(id),
              id_str_(id_str),
              name_(name),
              length_(0),
              junction_(ID_UNDEFINED),
              rule_(rule),
              last_permanent_lane_section_idx_(IDX_UNDEFINED),
              last_temporary_lane_section_idx_(IDX_UNDEFINED)
        {
        }
        ~Road();

        void Print() const;
        id_t GetId() const
        {
            return id_;
        }

        const std::string &GetIdStrRef() const
        {
            return id_str_;
        }

        std::string GetIdStr() const
        {
            return id_str_;
        }

        RoadRule GetRule() const
        {
            return rule_;
        }
        void SetName(const std::string &name)
        {
            name_ = name;
        }
        Geometry    *GetGeometry(unsigned int idx) const;
        unsigned int GetNumberOfGeometries() const
        {
            return static_cast<unsigned int>(geometry_.size());
        }

        /**
        Retrieve the lanesection specified by vector element index (idx)
        useful for iterating over all available lane sections, e.g:
        for (int i = 0; i < road->GetNumberOfLaneSections(); i++)
        {
                int n_lanes = road->GetLaneSectionByIdx(i)->GetNumberOfLanes();
        ...
        @param idx index into the vector of lane sections
        */
        LaneSection *GetLaneSectionByIdx(unsigned int idx) const;

        /**
        Retrieve the lanesection index at specified s-value
        @param s distance along the road segment
        @return index of the lane section on success, IDX_UNDEFINED on failure
        */
        idx_t GetLaneSectionIdxByS(double s, idx_t start_at = 0) const;

        /**
        Retrieve the lanesection at specified s-value
        @param s distance along the road segment
        */
        LaneSection *GetLaneSectionByS(double s, idx_t start_at = 0) const
        {
            return GetLaneSectionByIdx(GetLaneSectionIdxByS(s, start_at));
        }

        /**
        Retrieve the lanesection at specified s-value with layer preference
        @param s distance along the road segment
        @param preferred_layer preferred layer (temporary or permanent)
        @param start_at starting index for search optimization
        */
        LaneSection *GetLaneSectionByS(double s, Layer preferred_layer, idx_t start_at = 0) const
        {
            return GetLaneSectionByIdx(GetLaneSectionIdxByS(s, preferred_layer, start_at));
        }

        /**
        Retrieve the lanesection index at specified s-value with layer preference
        @param s distance along the road segment
        @param preferred_layer preferred layer (temporary or permanent)
        @param start_at starting index for search optimization
        @return index of the lane section on success, IDX_UNDEFINED on failure
        */
        idx_t GetLaneSectionIdxByS(double s, Layer preferred_layer, idx_t start_at = 0) const;

        /**
        Get lateral position of lane center, from road reference lane (lane id=0)
        Example: If lane id 1 is 5 m wide and lane id 2 is 4 m wide, then
        lane 1 center offset is 5/2 = 2.5 and lane 2 center offset is 5 + 4/2 = 7
        @param s distance along the road segment
        @param lane_id lane specifier, starting from center -1, -2, ... is on the right side, 1, 2... on the left
        */
        double GetCenterOffset(double s, int lane_id) const;

        /**
        Get lateral position of lane center with layer preference
        @param s distance along the road segment
        @param lane_id lane specifier, starting from center -1, -2, ... is on the right side, 1, 2... on the left
        @param preferred_layer preferred layer (temporary or permanent)
        */
        double GetCenterOffset(double s, int lane_id, Layer preferred_layer) const;

        /**
        Retrieve lane information at given s value from given lane id
        @param s distance along the road segment
        @param start_lane_section_idx index of the lane section to start search from
        @param start_lane_id lane id to start search from
        @param lane_info reference to LaneInfo object to be filled with lane information
        @return index of the lane section on success, or -1 on failure
        */
        int GetLaneInfoByS(double    s,
                           idx_t     start_lane_section_idx,
                           int       start_lane_id,
                           LaneInfo &lane_info,
                           int       laneTypeMask    = Lane::LaneType::LANE_TYPE_ANY_DRIVING,
                           Layer     preferred_layer = LAYER_PERMANENT) const;

        int            GetConnectingLaneId(RoadLink *road_link, int fromLaneId, id_t connectingRoadId, Layer preferred_layer = LAYER_PERMANENT) const;
        double         GetLaneWidthByS(double s, int lane_id) const;
        Lane::LaneType GetLaneTypeByS(double s, int lane_id) const;
        Lane::Material *GetLaneMaterialByS(double s, int lane_id) const;

        /**
        Look up friction from object-level <material> patches (e.g. <object type="patch">) at
        given road s/t position. Uses the object's outline polygon if present, otherwise its
        rectangular/circular bounding area (length/width/heading or radius).
        @param s road s coordinate
        @param t road t coordinate
        @param friction Reference parameter, set to resulting friction coefficient [-]
        @return true if any object friction patch applies at given position
        */
        bool         GetObjectFriction(double s, double t, double *friction) const;
        double       GetSpeedByS(double s) const;
        RoadType     GetRoadTypeByS(double s) const;
        bool         GetZAndPitchByS(double s, double *z_centerline, double *z_prim, double *z_primPrim, double *pitch, idx_t *index) const;
        bool         UpdateRollByS(double s, double *roadSuperElevationPrim, double *roll, idx_t *index) const;
        unsigned int GetNumberOfLaneSections() const
        {
            return static_cast<unsigned int>(lane_section_.size());
        }
        std::string GetName() const
        {
            return name_;
        }
        void SetLength(double length)
        {
            length_ = length;
        }
        double GetLength() const
        {
            return length_;
        }
        void SetJunction(id_t junction)
        {
            junction_ = junction;
        }
        id_t GetJunction() const
        {
            return junction_;
        }
        void AddLink(RoadLink *link)
        {
            link_.push_back(link);
        }
        void AddRoadType(double s, RoadTypeEntry *type)
        {
            type_[s] = type;
        }
        unsigned int GetNumberOfRoadTypes() const
        {
            return static_cast<unsigned int>(type_.size());
        }
        const std::map<double, RoadTypeEntry *> &GetRoadType() const;
        RoadLink                                *GetLink(LinkType type) const;
        void                                     AddLine(Line *line);
        void                                     AddArc(Arc *arc);
        void                                     AddSpiral(Spiral *spiral);
        void                                     AddPoly3(Poly3 *poly3);
        void                                     AddParamPoly3(ParamPoly3 *param_poly3);
        void                                     AddElevation(Elevation *elevation);
        void                                     AddSuperElevation(Elevation *super_elevation);
        void                                     AddLaneSection(LaneSection *lane_section);
        void                                     AddLaneOffset(LaneOffset *lane_offset);
        void                                     AddSignal(Signal *signal);
        void                                     AddObject(RMObject *object);
        void                                     AddTunnel(Tunnel *tunnel);
        Elevation                               *GetElevation(idx_t idx) const;
        Elevation                               *GetSuperElevation(idx_t idx) const;
        unsigned int                             GetNumberOfSignals() const;
        Signal                                  *GetSignal(idx_t idx) const;
        unsigned int                             GetNumberOfObjects() const
        {
            return static_cast<unsigned int>(object_.size());
        }
        RMObject    *GetRoadObject(idx_t idx) const;
        unsigned int GetNumberOfElevations() const
        {
            return static_cast<unsigned int>(elevation_profile_.size());
        }
        unsigned int GetNumberOfSuperElevations() const
        {
            return static_cast<unsigned int>(super_elevation_profile_.size());
        }
        unsigned int GetNumberOfTunnels() const
        {
            return static_cast<unsigned int>(tunnel_.size());
        }
        Tunnel *GetTunnel(idx_t idx) const
        {
            return (idx < tunnel_.size()) ? tunnel_[idx] : nullptr;
        }
        const std::vector<Tunnel *> &GetTunnels() const
        {
            return tunnel_;
        }
        double       GetLaneOffset(double s) const;
        double       GetLaneOffset(double s, Layer preferred_layer) const;
        double       GetLaneOffsetPrim(double s) const;
        double       GetLaneOffsetPrim(double s, Layer preferred_layer) const;
        unsigned int GetNumberOfLanes(double s) const;
        unsigned int GetNumberOfDrivingLanes(double s) const;
        Lane        *GetDrivingLaneByIdx(double s, idx_t idx) const;
        Lane        *GetDrivingLaneSideByIdx(double s, int side, idx_t idx) const;
        Lane        *GetDrivingLaneById(double s, int id) const;
        unsigned int GetNumberOfDrivingLanesSide(double s, int side) const;  // side = -1 right, 1 left

        /**
                Given a lane id, get connected lane id at another longitudinal location at the same road
                taking lane sections into account
                @param lane_id Start at this lane id
                @param s_start Start from this s value
                @param s_target Stop at this s value
                @return connected lane_id if found, else 0
        */
        int GetConnectedLaneIdAtS(int lane_id, double s_start, double s_target) const;

        /**
                Check if specified road is directly connected to at specified end of current one (this)
                @param road Road to check if connected with current one
                @param contact_point If not null it will contain the contact point of specified road
                @param fromLaneId If not zero, a connection from this lane must exist on specified road
                @return true if connection exist, else false
        */
        bool IsDirectlyConnected(const Road *road, LinkType link_type, ContactPointType *contact_point, int fromLaneId = 0) const;

        /**
                Check if specified road is directly connected, at least in one end of current one (this)
                @param road Road to check if connected with current one
                @param heading_change Optional return parameter. Absolute heading change (radians, 0..PI) when
                       moving from current road, in direction of travel, through the specified road: from the
                       current road's tangent at the connecting end to the tangent of the specified road at its
                       far end. For a connecting road in a junction this indicates how straight it goes. For
                       other roads the tangent at the contact point is used, i.e. the value is ~0 for smooth links.
                @param fromLaneId If not zero, a connection from this lane must exist on specified road
                @return true if connection exist, else false
        */
        bool IsDirectlyConnected(const Road *road, double *heading_change = 0, int fromLaneId = 0) const;

        /**
                Check if specified road is directly connected as successor to current one (this)
                @param road Road to check if connected with current one
                @param contact_point If not null it will contain the contact point of the successor road
                @param fromLaneId If not zero, a connection from this lane must exist on specified road
                @return true if connection exist, else false
        */
        bool IsSuccessor(const Road *road, ContactPointType *contact_point = 0, int fromLaneId = 0) const;

        /**
                Check if specified road is directly connected as predecessor to current one (this)
                @param road Road to check if connected with current one
                @param contact_point If not null it will contain the contact point of the predecessor road
                @param fromLaneId If not zero, a connection from this lane must exist on specified road
                @return true if connection exist, else false
        */
        bool IsPredecessor(const Road *road, ContactPointType *contact_point = 0, int fromLaneId = 0) const;

        /**
                Get width of road or one side of the road with respect to road reference line
                @param s Longitudinal position/distance along the road
                @param side Side of the road: -1=right, 1=left, 0=both
                @param laneTypeMask Bitmask specifying what lane types to consider - see Lane::LaneType
                @return Width (m)
        */
        double GetWidth(double s, int side, int laneTypeMask = Lane::LaneType::LANE_TYPE_ANY) const;  // side: -1=right, 1=left, 0=both

        /**
         * Calculate and set proper length for each lane section based on road geometry
         * This method should be called after all lane sections have been added to ensure
         * correct length calculations, especially for the last lane section
         */
        void CalculateLaneSectionLengths();

        int GetIntIdByStringId(const std::string &string_id);

    protected:
        id_t        id_;
        std::string id_str_;
        std::string name_;
        double      length_;
        id_t        junction_;
        RoadRule    rule_;

        std::map<double, Road::RoadTypeEntry *> type_;
        std::vector<RoadLink *>                 link_;
        std::vector<Geometry *>                 geometry_;
        std::vector<Elevation *>                elevation_profile_;
        std::vector<Elevation *>                super_elevation_profile_;
        std::vector<LaneSection *>              lane_section_;
        idx_t                                   last_permanent_lane_section_idx_;
        idx_t                                   last_temporary_lane_section_idx_;
        std::vector<LaneOffset *>               lane_offset_;
        std::vector<Signal *>                   signal_;
        std::vector<RMObject *>                 object_;
        std::vector<Tunnel *>                   tunnel_;
    };

    class LaneRoadLaneConnection
    {
    public:
        LaneRoadLaneConnection()
        {
        }
        LaneRoadLaneConnection(int lane_id, id_t connecting_road_id, int connecting_lane_id)
        {
            lane_id_            = lane_id;
            connecting_road_id_ = connecting_road_id;
            connecting_lane_id_ = connecting_lane_id;
        }
        void SetLane(int id)
        {
            lane_id_ = id;
        }
        void SetConnectingRoad(id_t id)
        {
            connecting_road_id_ = id;
        }
        void SetConnectingLane(int id)
        {
            connecting_lane_id_ = id;
        }
        int GetLaneId() const
        {
            return lane_id_;
        }
        id_t GetConnectingRoadId() const
        {
            return connecting_road_id_;
        }
        int GetConnectinglaneId() const
        {
            return connecting_lane_id_;
        }

        ContactPointType contact_point_ = ContactPointType::CONTACT_POINT_UNDEFINED;

    private:
        int  lane_id_            = 0;
        id_t connecting_road_id_ = ID_UNDEFINED;
        int  connecting_lane_id_ = 0;
    };

    class JunctionLaneLink
    {
    public:
        JunctionLaneLink(int from, int to) : from_(from), to_(to)
        {
        }
        int  from_;
        int  to_;
        void Print() const
        {
            printf("JunctionLaneLink: from %d to %d\n", from_, to_);
        }
    };

    class Connection
    {
    public:
        Connection(Road *incoming_road, Road *connecting_road, ContactPointType contact_point);
        ~Connection();
        unsigned int GetNumberOfLaneLinks() const
        {
            return static_cast<unsigned int>(lane_link_.size());
        }
        JunctionLaneLink *GetLaneLink(unsigned int idx) const
        {
            return lane_link_[idx];
        }
        int   GetConnectingLaneId(int incoming_lane_id) const;
        Road *GetIncomingRoad() const
        {
            return incoming_road_;
        }
        Road *GetConnectingRoad() const
        {
            return connecting_road_;
        }
        ContactPointType GetContactPoint() const
        {
            return contact_point_;
        }
        void AddJunctionLaneLink(int from, int to);
        void Print() const;

    private:
        Road                           *incoming_road_;
        Road                           *connecting_road_;
        ContactPointType                contact_point_;
        std::vector<JunctionLaneLink *> lane_link_;
    };

    typedef struct
    {
        int         signalId_;
        std::string type_;
    } Control;

    class Controller
    {
    public:
        Controller() : id_(0), name_(""), sequence_(0)
        {
        }
        Controller(id_t id, const std::string &name, int sequence = 0) : id_(id), name_(name), sequence_(sequence)
        {
        }

        void AddControl(Control ctrl)
        {
            control_.push_back(ctrl);
        }
        unsigned int GetNumberOfControls() const
        {
            return static_cast<unsigned int>(control_.size());
        }
        Control *GetControl(unsigned int index)
        {
            return (index < control_.size()) ? &control_[index] : nullptr;
        }

        id_t GetId() const
        {
            return id_;
        }
        std::string GetName() const
        {
            return name_;
        }
        int GetSequence() const
        {
            return sequence_;
        }

    private:
        id_t                 id_;
        std::string          name_;
        int                  sequence_;
        std::vector<Control> control_;
    };

    typedef struct
    {
        id_t        id_;
        std::string type_;
        int         sequence_;
    } JunctionController;

    class Junction
    {
    public:
        typedef enum
        {
            DEFAULT,
            DIRECT,
            VIRTUAL  // not supported yet
        } JunctionType;

        typedef enum
        {
            RANDOM,
            SELECTOR_ANGLE,  // choose road which heading (relative incoming road) is closest to specified angle
        } JunctionStrategyType;

        Junction(id_t id, const std::string &id_str, const std::string &name, JunctionType type) : id_(id), id_str_(id_str), name_(name), type_(type)
        {
            SetGlobalId();
        }
        ~Junction();
        id_t GetId() const
        {
            return id_;
        }
        std::string GetName() const
        {
            return name_;
        }
        unsigned int GetNumberOfConnections() const
        {
            return static_cast<unsigned int>(connection_.size());
        }
        unsigned int           GetNumberOfRoadConnections(id_t roadId, int laneId) const;
        LaneRoadLaneConnection GetRoadConnectionByIdx(id_t  roadId,
                                                      int   laneId,
                                                      idx_t idx,
                                                      int   laneTypeMask = Lane::LaneType::LANE_TYPE_ANY_DRIVING) const;
        void                   AddConnection(Connection *connection)
        {
            connection_.push_back(connection);
        }
        unsigned int GetNoConnectionsFromRoadId(id_t incomingRoadId) const;
        Connection  *GetConnectionByIdx(idx_t idx) const
        {
            return connection_[idx];
        }
        id_t GetConnectingRoadIdFromIncomingRoadId(id_t incomingRoadId, idx_t index) const;
        void Print() const;
        bool IsOsiIntersection() const;
        id_t GetGlobalId() const
        {
            return global_id_;
        }
        void         SetGlobalId();
        unsigned int GetNumberOfControllers() const
        {
            return static_cast<unsigned int>(controller_.size());
        }
        JunctionController *GetJunctionControllerByIdx(idx_t index);
        void                AddController(JunctionController controller)
        {
            controller_.push_back(controller);
        }
        Road        *GetRoadAtOtherEndOfConnectingRoad(Road *connecting_road, Road *incoming_road) const;
        JunctionType GetType() const
        {
            return type_;
        }
        const std::string &GetIdStrRef() const
        {
            return id_str_;
        }
        std::string GetIdStr() const
        {
            return id_str_;
        }
        void SetId(id_t id)
        {
            id_ = id;
        }

        const std::vector<Connection *> &GetConnections() const
        {
            return connection_;
        }

    private:
        std::vector<Connection *>       connection_;
        std::vector<JunctionController> controller_;
        id_t                            id_;
        std::string                     id_str_;
        id_t                            global_id_;
        std::string                     name_;
        JunctionType                    type_;
    };

    typedef struct
    {
        double      a_;
        std::string axis_;
        double      b_;
        std::string ellps_;
        double      k_;  // scale factor, from either +k or +k_0 (aliases in PROJ)
        double      lat_0_;
        double      lon_0_;
        double      lon_wrap_;
        double      over_;
        std::string pm_;
        std::string proj_;
        std::string units_;
        std::string vunits_;
        double      x_0_;
        double      y_0_;
        std::string datum_;
        std::string geo_id_grids_;
        double      zone_;
        int         towgs84_;
        std::string orig_georef_str_;
    } GeoReference;

    struct GeoOffset  // Only available in OSI 3.7.0
    {
        double      x_   = 0.0;
        double      y_   = 0.0;
        double      z_   = 0.0;
        double      hdg_ = 0.0;
        std::string orig_geooffset_str_;
    };

    class OpenDrive
    {
    public:
        OpenDrive() : speed_unit_(SpeedUnit::UNDEFINED), versionMajor_(0), versionMinor_(0)
        {
            Init();
        }
        OpenDrive(const char *filename);
        ~OpenDrive();
        void Reset(bool reuse_odr = false);
        void Init();

        /**
                Clear all allocated data and reset counters
        */
        void Clear(bool reuse_odr = false);

        /**
                Load a road network, specified in an OpenDRIVE XML file
                @param filename OpenDRIVE file
                @param replace If true any old road data will be erased, else new will be added to the old
                @return true on success, false on failure
        */
        bool LoadOpenDriveFile(const char *filename, bool replace = true);

        /**
                Load a road network, specified in an OpenDRIVE XML string
                @param xml_string OpenDRIVE content
                @param replace If true any old road data will be erased, else new will be added to the old
                @return true on success, false on failure
        */
        bool LoadOpenDriveFromXMLString(const char *xml_string, bool replace = true);

        /**
                Initialize the global ids for lanes
        */
        void InitGlobalLaneIds();

        /**
                Get the filename of currently loaded OpenDRIVE file
        */
        std::string GetOpenDriveFilename() const
        {
            return odr_filename_;
        }

        /**
                Setting information based on the OSI standards for OpenDrive elements
        */
        bool SetRoadOSI();

        /**
        Check if given point candidate should be added, if so add it as well
        @param pos_pivot Previous stored point
        @param pos_candidate New candidate point to check
        @param pos_last_ok Last approved candidate point
        @param x0 First point for OSI requirement check
        @param y0 First point for OSI requirement check
        @param x1 Second point for OSI requirement check
        @param y1 Second point for OSI requirement check
        @param step Returns updated step size for next candidate, from pivot point
        @param osi_requirement Returns result of OSI requirement check
        @param osi_point Vector to store point if candidate is approved
        @param insert Returns insert mode indicating overshoot and need to recheck with smaller step
        @return 1 if point was added, 2 if added endpoint, else 0 indicating not done
        */
        int  CheckAndAddOSIPoint(Position                 &pos_pivot,
                                 Position                 &pos_candidate,
                                 Position                 &pos_last_ok,
                                 std::vector<double>      &x0,
                                 std::vector<double>      &y0,
                                 std::vector<double>      &x1,
                                 std::vector<double>      &y1,
                                 std::vector<double>      &x_last_ok,
                                 std::vector<double>      &y_last_ok,
                                 double                   &step,
                                 bool                     &osi_requirement,
                                 std::vector<PointStruct> &osi_point,
                                 bool                     &insert,
                                 const double              s_max) const;
        bool CheckLaneOSIRequirement(std::vector<double> x0, std::vector<double> y0, std::vector<double> x1, std::vector<double> y1) const;
        void SetLaneOSIPoints();
        void SetRoadMarkOSIPoints();

        /**
                Checks all lanes - if a lane has RoadMarks it does nothing. If a lane does not have roadmarks
                then it creates a LaneBoundary following the lane border (left border for left lanes, right border for right lanes)
        */
        void SetLaneBoundaryPoints();

        /**
                Create tunnel road objects from lane boundary OSI points
        */
        void CreateTunnelOSIPointsAndObjects();

        /**
                Retrieve a road segment specified by road ID
                @param id road ID as specified in the OpenDRIVE file
        */
        Road *GetRoadById(id_t id) const;

        /**
                Retrieve a road segment specified by road vector element index
                useful for iterating over all available road segments, e.g:
                for (int i = 0; i < GetNumOfRoads(); i++)
                {
                        int n_lanes = GetRoadyIdx(i)->GetNumberOfLanes();
                ...
                @param idx index into the vector of roads
        */
        Road        *GetRoadByIdx(idx_t idx) const;
        Road        *GetRoadByIdStr(const std::string &id_str) const;
        Junction    *GetJunctionByIdStr(const std::string &id_str) const;
        Geometry    *GetGeometryByIdx(idx_t road_idx, idx_t geom_idx) const;
        idx_t        GetTrackIdxById(id_t id) const;
        id_t         GetTrackIdByIdx(idx_t idx) const;
        unsigned int GetNumOfRoads() const
        {
            return static_cast<unsigned int>(road_.size());
        }
        Junction *GetJunctionById(id_t id) const;
        Junction *GetJunctionByIdx(idx_t idx) const;

        unsigned int GetNumOfJunctions() const
        {
            return static_cast<unsigned int>(junction_.size());
        }

        bool IsIndirectlyConnected(id_t   road1_id,
                                   id_t   road2_id,
                                   id_t *&connecting_road_id,
                                   int  *&connecting_lane_id,
                                   int    lane1_id = 0,
                                   int    lane2_id = 0) const;

        /**
        Add any missing connections so that road connectivity is two-ways
        Look at all road connections, and make sure they are defined both ways
        @param idx index into the vector of roads
        @return number of added connections
        */
        int CheckConnections();

        /**
        Check that the link connects to given road at given contact point, as predecessor or successor
        @param road Expected road
        @param link Link to check
        @expected_contact_point_type Expected contact point
        */
        int CheckLink(Road *road, RoadLink *link, ContactPointType expected_contact_point_type);

        /**
        Check link road ID and contact point
        @param road which ID to match the one in the link
        @param link Link
        @expected_contact_point_type Expected contact point
        */
        int CheckConnectedRoad(Road *road, ContactPointType expected_contact_point_type, RoadLink *link);

        int                CheckJunctionConnection(Junction *junction, Connection *connection) const;
        static std::string ContactPointType2Str(ContactPointType type);
        static std::string ElementType2Str(RoadLink::ElementType type);
        static std::string LinkType2Str(LinkType linkType);

        unsigned int GetNumberOfControllers() const
        {
            return static_cast<unsigned int>(controller_.size());
        }
        Controller *GetControllerByIdx(idx_t index);
        Controller *GetControllerById(id_t id);
        void        AddController(Controller controller)
        {
            controller_.push_back(controller);
        }

        GeoReference *GetGeoReference();
        std::string   GetGeoReferenceOriginalString() const;
        std::string   GetGeoOffsetOriginalString() const;
        std::string   GetGeoReferenceAsString() const;
        void          ParseGeoLocalization(const std::string &geoLocalization);

        bool GeoPositionToCartesian(double latitude, double longitude, double &x, double &y) const;
        bool CartesianToGeoPosition(double x, double y, double &latitude, double &longitude) const;

        void ParseGeoOffset(const std::string &geo_offset);

        bool LoadSignalsByCountry(const std::string &country);

        void SetSpeedUnit(SpeedUnit unit)
        {
            speed_unit_ = unit;
        }
        /**
                Get first specified speed unit (in road type elements). MS is default.
                @return 0=Undefined, 1=km/h 2=m/s, 3=mph
        */
        SpeedUnit GetSpeedUnit() const
        {
            return speed_unit_;
        }

        int GetVersionMajor() const
        {
            return versionMajor_;
        }
        int GetVersionMinor() const
        {
            return versionMinor_;
        }

        double GetFriction() const
        {
            return friction_.Get();
        }

        void SetFriction(double friction)
        {
            return friction_.Set(friction);
        }

        const GeoOffset &GetGeoOffset() const
        {
            return geo_offset_;
        }

        void Print() const;

        // used for optimization when single friction value throughout the whole road network
        struct GlobalFriction
        {
            bool   set_      = false;
            double friction_ = FRICTION_DEFAULT;

            void   Set(double friction);
            double Get() const;
            void   Reset();
        };

        id_t GenerateRoadId();
        void EstablishUniqueIds(pugi::xml_node &parent, const std::string &name, std::vector<std::pair<id_t, std::string>> &ids);
        id_t LookupRoadIdFromStr(const std::string &id_str);
        id_t LookupJunctionIdFromStr(const std::string &id_str);

        std::vector<Signal *> GetDynamicSignals()
        {
            return dynamic_signals_;
        }
        void ResetDynamicSignals();

        /**
                Get the global ID counter value right after the road network was parsed,
                i.e. the first global ID available for entities etc. when reusing the road network
        */
        id_t GetGlobalIdCounterAfterLoad() const
        {
            return global_id_counter_after_load_;
        }

        Outline *CreateContinuousRepeatOutline(Road  *r,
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
                                               double rzOffsetEnd);

    private:
        pugi::xml_node                            root_node_;
        std::vector<Road *>                       road_;
        std::vector<Junction *>                   junction_;
        std::vector<Controller>                   controller_;
        GeoReference                              geo_ref_;
        GeoOffset                                 geo_offset_;
        void                                     *proj_context_     = nullptr;
        void                                     *geo_to_cartesian_ = nullptr;
        void                                     *cartesian_to_geo_ = nullptr;
        std::string                               odr_filename_;
        id_t                                      global_id_counter_after_load_ = 0;
        std::map<std::string, std::string>        signals_types_;
        SpeedUnit                                 speed_unit_;  // First specified speed unit. MS is default. Undefined if no speed entries.
        int                                       versionMajor_;
        int                                       versionMinor_;
        GlobalFriction                            friction_;
        std::vector<std::pair<id_t, std::string>> road_ids_;
        std::vector<std::pair<id_t, std::string>> junction_ids_;
        std::vector<Signal *>                     dynamic_signals_;
        bool                                      roads_sorted_ = true;
        idx_t                                     FindRoadIdxById(id_t id) const;
        id_t                                      LookupIdFromStr(std::vector<std::pair<id_t, std::string>> &ids, const std::string &id_str);
        bool                                      ParseOpenDriveXML(const pugi::xml_document &doc);
    };

    typedef struct
    {
        double         pos[3];       // position, in global coordinate system
        double         heading;      // road heading at steering target point
        double         pitch;        // road pitch (inclination) at steering target point
        double         roll;         // road roll (camber) at steering target point
        double         width;        // lane width
        double         curvature;    // road curvature at steering target point
        double         speed_limit;  // speed limit given by OpenDRIVE type entry
        Road::RoadType road_type;
        Road::RoadRule road_rule;
        id_t           roadId;      // road ID
        id_t           junctionId;  // junction ID (-1 if not in a junction)
        int            laneId;      // lane ID
        double         laneOffset;  // lane offset (lateral distance from lane center)
        double         s;           // s (longitudinal distance along reference line)
        double         t;           // t (lateral distance from reference line)
        double         friction;    // lane material friction
        Lane::LaneType lane_type;
    } RoadLaneInfo;

    typedef struct
    {
        RoadLaneInfo road_lane_info;   // Road info at probe target position
        double       relative_pos[3];  // probe target position relative vehicle (pivot position object) coordinate system
        double       relative_h;       // heading angle to probe target from and relatove to vehicle (pivot position)
    } RoadProbeInfo;

    typedef struct
    {
        double ds;            // delta s (longitudinal distance)
        double dt;            // delta t (lateral distance)
        int    dLaneId;       // delta laneId (increasing left and decreasing to the right)
        double dx;            // delta x (world coordinate system)
        double dy;            // delta y (world coordinate system)
        bool   dOppLane;      // true if the two position objects are in opposite sides of reference lane
        bool   dDirection;    // delta direction (are the two positions in the same direction or not)
        bool   dRoadAligned;  // true if road at pos B has same s-direction as road of pos A (along the connecting path)
    } PositionDiff;

    enum class CoordinateSystem
    {
        CS_UNDEFINED,
        CS_ENTITY,
        CS_LANE,
        CS_ROAD,
        CS_TRAJECTORY,
        CS_WORLD
    };

    enum class RelativeDistanceType
    {
        REL_DIST_UNDEFINED,
        REL_DIST_LATERAL,
        REL_DIST_LONGITUDINAL,
        REL_DIST_CARTESIAN,
        REL_DIST_EUCLIDIAN,
        REL_DIST_EUCLIDIAN_ABS,
        ENUM_SIZE
    };

    // Forward declarations
    class Route;
    class RMTrajectory;

    struct TrajVertex
    {
        double s           = 0;
        double x           = 0;
        double y           = 0;
        double z           = 0;
        double h           = 0;
        double pitch       = 0;
        double r           = 0;
        id_t   road_id     = ID_UNDEFINED;  // ID_UNDEFINED indicates no valid road position. Use X, Y instead.
        double time        = 0;
        double speed       = 0;  // speed at vertex point/start of segment
        double acc         = 0;  // acceleration along the segment
        double param       = 0;
        int    pos_mode    = 0;  // resolved alignment bitmask after calculation, see Position::PosMode enum
        double h_true      = 0;  // true trajectory heading, calculated based on polyline approximation
        double wheel_angle = 0;  // wheel angle at vertex point/start of segment
    };

    class Position
    {
    public:
        typedef enum
        {
            SHORTEST,
            FASTEST,
            MIN_INTERSECTIONS
        } RouteStrategy;

        enum class PositionType
        {
            NORMAL,
            ROUTE,
            RELATIVE_OBJECT,
            RELATIVE_WORLD,
            RELATIVE_LANE,
            RELATIVE_ROAD
        };

        enum class OrientationType
        {
            ORIENTATION_RELATIVE,
            ORIENTATION_ABSOLUTE
        };

        enum class LookAheadMode
        {
            LOOKAHEADMODE_AT_LANE_CENTER,
            LOOKAHEADMODE_AT_ROAD_CENTER,
            LOOKAHEADMODE_AT_CURRENT_LATERAL_OFFSET,
        };

        enum class ReturnCode
        {
            ERROR_OFF_ROAD       = -5,
            ERROR_NOT_ON_ROUTE   = -4,
            ERROR_END_OF_ROUTE   = -3,
            ERROR_END_OF_ROAD    = -2,
            ERROR_GENERIC        = -1,
            OK                   = 0,
            ENTERED_NEW_ROAD     = 1,  // position moved into a new road segment
            MADE_JUNCTION_CHOICE = 2,  // position moved into a junction and made a choice
            REACHED_END_OF_LANE  = 3,  // position reached end of lane with no connection, possibly snapped to neighbor lane
        };

        enum class UpdateTrackPosMode
        {
            UPDATE_NOT_XYZH,
            UPDATE_XYZ,
            UPDATE_XYZH
        };

        enum class OrientationSetMask
        {
            H = 1 << 0,
            P = 1 << 1,
            R = 1 << 2
        };

        enum class PositionStatusMode
        {
            POS_STATUS_END_OF_ROAD  = (1 << 0),
            POS_STATUS_END_OF_ROUTE = (1 << 1)
        };

        // Modes for interpret Z, Head, Pitch, Roll coordinate value as absolute or relative
        // grouped as bitmask: 0000 => skip/use current, 0001=DEFAULT, 0011=ABS, 0111=REL
        // example: Relative Z, Absolute H, Default R, Current P = Z_REL | H_ABS | R_DEF = 4151 = 0001 0000 0011 0111
        typedef enum
        {
            UNDEFINED             = 0,
            Z_SET                 = 1,  // 0001
            Z_DEFAULT             = 1,  // 0001
            Z_ABS                 = 3,  // 0011
            Z_REL                 = 7,  // 0111
            Z_MASK                = 7,  // 0111
            H_SET                 = Z_SET << 4,
            H_DEFAULT             = Z_DEFAULT << 4,
            H_ABS                 = Z_ABS << 4,
            H_REL                 = Z_REL << 4,
            H_MASK                = Z_MASK << 4,
            P_SET                 = Z_SET << 8,
            P_DEFAULT             = Z_DEFAULT << 8,
            P_ABS                 = Z_ABS << 8,
            P_REL                 = Z_REL << 8,
            P_MASK                = Z_MASK << 8,
            R_SET                 = Z_SET << 12,
            R_DEFAULT             = Z_DEFAULT << 12,
            R_ABS                 = Z_ABS << 12,
            R_REL                 = Z_REL << 12,
            R_MASK                = Z_MASK << 12,
            SNAP_TO_ROUTE_SET     = Z_SET << 16,  // Map position to closest lane along route (if 1) or any lane (if 0)
            SNAP_TO_ROUTE_DEFAULT = Z_DEFAULT << 16,
            SNAP_TO_ROUTE_OFF     = Z_ABS << 16,
            SNAP_TO_ROUTE_ON      = Z_REL << 16,
            SNAP_TO_ROUTE_MASK    = Z_MASK << 16,
        } PosMode;

        // Types of position modes
        enum class PosModeType
        {
            SET    = 1,  // 0x001 Used by explicit set functions
            UPDATE = 2,  // 0x010 Used by controllers updating the position
            INIT   = 4,  // 0x100 Indicate mode at initialization, i.e. what components were set (ABS) and not (REL)
            ALL    = 7,  // 0x111 Used to set all modes at once
        };

        // Direction strategy for moving along the s axis
        enum class MoveDirectionMode
        {
            HEADING_DIRECTION = 0,  // based on entity heading
            ROAD_DIRECTION    = 1,  // reference line s axis
            LANE_DIRECTION    = 2   // driving direction
        };

        bool CheckBitsEqual(int input, int mask, int bits) const
        {
            return (input & mask) == (bits & mask);
        }

        enum class DirectionMode
        {
            ALONG_S,
            ALONG_LANE
        };

        explicit Position();
        explicit Position(id_t track_id, double s, double t);
        explicit Position(id_t track_id, int lane_id, double s, double offset);
        explicit Position(double x, double y, double z, double h, double p, double r);
        explicit Position(double x, double y, double z, double h, double p, double r, bool calculateTrackPosition);
        Position(const Position &other);
        Position(Position &&other);
        Position &operator=(const Position &other);
        Position &operator=(Position &&other);
        ~Position();

        // Duplicate the position from other position object
        void Duplicate(const Position &from);

        // Copy only location data from other position object
        void CopyLocation(const Position &from);

        // Copy only stae data (speed, acc...) from other position object
        void CopyState(const Position &from);

        // Copy only config data (snapLaneType...) from other position object
        void CopyConfig(const Position &from);

        void Clean();

        void              Init();
        static bool       LoadOpenDrive(const char *filename);
        static bool       LoadOpenDrive(const OpenDrive *odr);
        static bool       LoadOpenDriveFromXMLString(const char *xml_string);
        static OpenDrive *GetOpenDrive();
        int               GotoClosestDrivingLaneAtCurrentPosition();

        /**
        Specify position by track coordinate (road_id, s, t) using current UPDATE mode
        @param track_id Id of the road (track)
        @param s Distance to the position along and from the start of the road (track)
        @param updateXY update world coordinates x, y... as well - or not
        @param updateRoute update route position, find closest point along route
        @return Non zero return value indicates error of some kind
        */
        ReturnCode SetTrackPos(id_t track_id, double s, double t, bool UpdateXY = true);

        /**
        Specify position by lane coordinate (road_id, s, t) with specified mode
        @param track_id Id of the road (track)
        @param s Distance to the position along and from the start of the road (track)
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param updateXY update world coordinates x, y... as well - or not
        @return Non zero return value indicates error of some kind
        */
        ReturnCode SetTrackPosMode(id_t track_id, double s, double t, int mode, bool UpdateXY = true);
        void       ForceLaneId(int lane_id, Layer preferred_layer = LAYER_PERMANENT);

        /**
        Specify position by lane coordinate (road_id, lane_id, s, lane offset) using current UPDATE mode
        @param track_id Id of the road (track)
        @param lane_id Id of the lane
        @param s Distance to the position along and from the start of the road (track)
        @param offset Lateral distance from lane center
        @param lane_section_idx Optional index of lane section to start search from
        @return Non zero return value indicates error of some kind
        */
        ReturnCode SetLanePos(id_t   track_id,
                              int    lane_id,
                              double s,
                              double offset,
                              idx_t  lane_section_idx = IDX_UNDEFINED,
                              Layer  preferred_layer  = LAYER_PERMANENT);

        /**
        Specify position by lane coordinate (road_id, lane_id, s, lane offset) with specified mode
        @param track_id Id of the road (track)
        @param lane_id Id of the lane
        @param s Distance to the position along and from the start of the road (track)
        @param offset Lateral distance from lane center
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param lane_section_idx Optional index of lane section to start search from
        @return Non zero return value indicates error of some kind
        */
        ReturnCode SetLanePosMode(id_t   track_id,
                                  int    lane_id,
                                  double s,
                                  double offset,
                                  int    mode,
                                  idx_t  lane_section_idx = IDX_UNDEFINED,
                                  Layer  preferred_layer  = LAYER_PERMANENT);

        Position::ReturnCode SetLaneBoundaryPos(id_t track_id, int lane_id, double s, idx_t lane_section_idx = IDX_UNDEFINED);
        void                 SetRoadMarkPos(id_t   track_id,
                                            int    lane_id,
                                            idx_t  roadmark_idx,
                                            idx_t  roadmarktype_idx,
                                            idx_t  roadmarkline_idx,
                                            double s,
                                            double offset,
                                            idx_t  lane_section_idx = IDX_UNDEFINED);

        /**
        Specify position by cartesian x, y, z and heading, pitch, roll using current SET mode
        @param x x
        @param y y
        @param z z (if std::nan("") it will be ignored/no change)
        @param h heading
        @param p pitch (if std::nan("") it will be ignored/no change)
        @param r roll (if std::nan("") it will be ignored/no change)
        @param updateTrackPos True: road position will be calculated False: don't update road position
        @return Non zero return value indicates error of some kind
        */
        int SetInertiaPos(double x, double y, double z, double h, double p, double r, bool updateTrackPos = true);

        /**
        Specify position by cartesian x, y, z and heading, pitch, roll using specified mode
        @param x x
        @param y y
        @param z z (if std::nan("") it will be aligned to road)
        @param h heading
        @param p pitch (if std::nan("") it will be ignored/no change)
        @param r roll (if std::nan("") it will be ignored/no change)
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param updateTrackPos True: road position will be calculated False: don't update road position
        @return Non zero return value indicates error of some kind
        */
        int SetInertiaPosMode(double x, double y, double z, double h, double p, double r, int mode, bool updateTrackPos = true);

        /**
        Specify position by cartesian x, y and heading using current SET mode for heading and UPDATE mode for pitch and roll
        @param x x
        @param y y
        @param h heading
        @param updateTrackPos True: road position will be calculated False: don't update road position
        @return Non zero return value indicates error of some kind
        */
        int SetInertiaPos(double x, double y, double h, bool updateTrackPos = true);

        /**
        Specify position by cartesian x, y and heading. Z, pitch and roll will be set to zero.
        Heading, Z, pitch and roll will be aligned to road according to specified mode.
        @param x x
        @param y y
        @param h heading
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param updateTrackPos True: road position will be calculated False: don't update road position
        @return Non zero return value indicates error of some kind
        */
        int  SetInertiaPosMode(double x, double y, double h, int mode, bool updateTrackPos = true);
        void SetHeading(double heading, bool evaluate = true);
        void SetHeadingRelative(double heading, bool evaluate = true);
        void SetHeadingRelativeRoadDirection(double heading, bool evaluate = true);
        void SetHeadingRoad(double heading, bool evaluate = true);
        void SetRoll(double roll, bool evaluate = true);
        void SetRollRelative(double roll, bool evaluate = true);
        void SetRollRoad(double roll, bool evaluate = true);
        void SetPitch(double pitch, bool evaluate = true);
        void SetPitchRelative(double pitch, bool evaluate = true);
        void SetPitchRoad(double pitch, bool evaluate = true);
        void SetZ(double z);
        void SetZCenterline(double z);
        void SetZRelative(double z);

        /**
        Call this to resolve orientation alignment wrt road
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        */
        void EvaluateHPR(int mode);

        /**
        Call this to resolve orientation alignment wrt road, using current SET mode
        */
        void EvaluateHPR();

        /**
        Specify position by cartesian coordinate (x, y, z, h)
        @param x X-coordinate
        @param y Y-coordinate
        @param z Z-coordinate
        @param h Heading
        @param connectedOnly If true only roads that can be reached from current position will be considered, if false all roads will be considered
        @param roadId If != -1 only this road will be considered else all roads will be searched
        @param check_overlapping_roads If true all roads ovlerapping the position will be registered (with some performance penalty)
        @param along_route If true only roads along currently assigned route, if any, are considered
        @return Non zero return value indicates error of some kind
        */
        ReturnCode XYZ2TrackPos(double x3,
                                double y3,
                                double z3,
                                int    mode                    = PosMode::UNDEFINED,
                                bool   connectedOnly           = false,
                                id_t   roadId                  = ID_UNDEFINED,
                                bool   check_overlapping_roads = false,
                                bool   along_route             = false);

        int TeleportTo(Position *position);

        ReturnCode MoveToConnectingRoad(RoadLink         *road_link,
                                        ContactPointType &contact_point_type,
                                        double            junctionSelectorAngle = -1.0,
                                        Layer             preferred_layer       = LAYER_PERMANENT);

        void SetRelativePosition(Position *rel_pos, PositionType type);

        Position *GetRelativePosition() const
        {
            return rel_pos_;
        }

        void EvaluateRelation(bool release = false);

        int SetRoute(Route *route);
        int CalcRoutePosition();

        const Route *GetRoute() const
        {
            return route_;
        }
        Route *GetRoute()
        {
            return route_;
        }
        void CopyRoute(const Position &position);

        RMTrajectory *GetTrajectory() const;

        void DeleteTrajectory();

        void SetTrajectory(RMTrajectory *trajectory);

        /**
        Set the current position along the route.
        @param position A regular position created with road, lane or world coordinates
        @return Non zero return value indicates error of some kind
        */
        int SetRoutePosition(Position *position);

        /**
        Retrieve the S-value of the current route position. Note: This is the S along the
        complete route, not the actual individual roads.
        */
        double GetRouteS() const;
        /**
        Move current position forward, or backwards, ds meters along the route
        @param ds Distance to move, negative will move backwards
        @param actualDistance Distance considering lateral offset and curvature (true/default) or along centerline (false)
        @return Non zero return value indicates error of some kind, most likely End Of Route
        */
        ReturnCode MoveRouteDS(double ds, bool actualDistance = true);

        /**
        Move current position to specified S-value along the route
        @param route_s Distance to move, negative will move backwards
        @return Non zero return value indicates error of some kind, most likely End Of Route
        */
        ReturnCode SetRouteS(double route_s);

        /**
        Move to specified lane position along the route
        @param path_s Longitudinal distance along the route from start of route
        @param lane_id Lane ID at target position
        @param lane_offset Lateral lane offset at target position
        @return Non zero return value indicates error of some kind
        */
        int SetRouteLanePosition(Route *route, double path_s, int lane_id, double lane_offset);

        /**
        Move to specified road position along the route
        @param path_s Longitudinal distance along the route from start of route
        @param t Lateral offset from road centerline at target position
        @return Non zero return value indicates error of some kind
        */
        int SetRouteRoadPosition(Route *route, double path_s, double t);

        /**
        Move current position forward, or backwards, ds meters along the trajectory
        @param ds Distance to move, negative will move backwards
        @return Non zero return value indicates error of some kind
        */
        int MoveTrajectoryDS(double ds);

        /**
        Move current position to specified S-value along the trajectory
        @param trajectory_s Distance from start of the trajectory
        @return Non zero return value indicates error of some kind
        */
        int SetTrajectoryS(double trajectory_s, bool update = true);

        int SetTrajectoryPosByTime(double time);

        /**
        Retrieve the S-value of the current trajectory position
        */
        double GetTrajectoryS() const;

        /**
        Move current position to specified T-value along the trajectory
        @param trajectory_t Lateral distance from trajectory at current s-value
        @return Non zero return value indicates error of some kind
        */
        int SetTrajectoryT(double trajectory_t, bool update = true);

        /**
        Retrieve the T-value of the current trajectory position
        */
        double GetTrajectoryT() const
        {
            return t_trajectory_;
        }

        /**
        Straight (not route) distance between the current position and the one specified in argument
        @param target_position The position to measure distance from current position.
        @param x (meter). X component, in local coordinate system, of the relative distance vector.
        @param y (meter). Y component, in local coordinate system, of the relative distance vector.
        @return distance (meter). Negative if the specified position is behind the current one.
        */
        double getRelativeDistance(double targetX, double targetY, double &x, double &y) const;

        /**
        Find out the difference between two position objects, in effect subtracting the values
        It can be used to calculate the distance from current position to another one (pos_b)
        @param pos_b The position from which to subtract the current position (this position object)
        @param diff Return argument, a struct that will contain the result. dx and dy will only be set when no route found.
        @param bothDirections Set to true in order to search also backwards from object
        @param maxDist Don't look further than this
        @return true if position found and parameter values are valid, else false
        */
        bool Delta(Position *pos_b, PositionDiff &diff, bool bothDirections = true, double maxDist = LARGE_NUMBER) const;

        /**
        Find out the distance, on specified system and type, between two position objects
        @param pos_b The position from which to subtract the current position (this position object)
        @param cs Coordinate system used for the measurement, see roadmanager::Position::CoordinateSystem enum
        @param relDistType Relative distance type, see roadmanager::Position::RelativeDistanceType enum
        @param dist Distance (output parameter)
        @param maxDist Don't look further than this
        @return 0 if position found and parameter values are valid, else -1
        */
        int Distance(Position *pos_b, CoordinateSystem cs, RelativeDistanceType relDistType, double &dist, double maxDist = LARGE_NUMBER) const;

        /**
        Find out the distance, on specified system and type, to a world x, y position
        @param x X coordinate of position from which to subtract the current position (this position object)
        @param y Y coordinate of position from which to subtract the current position (this position object)
        @param cs Coordinate system used for the measurement, see roadmanager::Position::CoordinateSystem enum
        @param relDistType Relative distance type, see roadmanager::Position::RelativeDistanceType enum
        @param dist Distance (output parameter)
        @param maxDist Don't look further than this
        @return 0 if position found and parameter values are valid, else -1
        */
        int Distance(double x, double y, CoordinateSystem cs, RelativeDistanceType relDistType, double &dist, double maxDist = LARGE_NUMBER) const;

        /**
        Is the current position ahead of the one specified in argument
        This method is more efficient than getRelativeDistance
        @param target_position The position to compare the current to.
        @return true of false
        */
        bool IsAheadOf(Position target_position) const;

        /**
        Get information suitable for driver modeling of a point at a specified distance from object along the road ahead
        @param lookahead_distance The distance, along the road, to the point
        @param data Struct to fill in calculated values, see typdef for details
        @param lookAheadMode Measurement strategy: Along reference lane, lane center or current lane offset. See roadmanager::Position::LookAheadMode
        @param along_route Follow any defined route (true) or default routing (false)
        enum
        @return 0 if successful, other codes see Position::ReturnCode
        */
        ReturnCode GetProbeInfo(double lookahead_distance, RoadProbeInfo *data, LookAheadMode lookAheadMode, bool along_route = false) const;

        /**
        Get information of current lane at a specified distance from object along the road ahead
        @param lookahead_distance The distance, along the road, to the point
        @param data Struct to fill in calculated values, see typdef for details
        @param lookAheadMode Measurement strategy: Along reference lane, lane center or current lane offset. See roadmanager::Position::LookAheadMode
        enum
        @return 0 if successful and normal, < 0 on some error, > 0 indicating some status, e.g. end of road. See Position::ReturnCode.
        */
        ReturnCode GetRoadLaneInfo(double lookahead_distance, RoadLaneInfo *data, LookAheadMode lookAheadMode) const;
        ReturnCode GetRoadLaneInfo(RoadLaneInfo *data) const;

        /**
        Get information of current lane at a specified distance from object along the road ahead
        @param lookahead_distance The distance, along the road, to the point
        @param data Struct to fill in calculated values, see typdef for details
        @return 0 if successful, -1 if not. See Position::ReturnCode for further info.
        */
        ReturnCode CalcProbeInfo(Position *target, RoadProbeInfo *data) const;

        double DistanceToDS(double ds);

        /**
        Move position along the road network, forward or backward, from the current position
        It will automatically follow connecting lanes between connected roads
        If reaching a junction, choose way according to specified junctionSelectorAngle (-1.0 = random)
        @param ds distance to move from current position
        @param dLaneOffset delta lane offset (adding to current position lane offset)
        @param junctionSelectorAngle Desired direction [0:2pi] from incoming road direction (angle = 0), set -1 to randomize
        @param actualDistance Distance considering lateral offset and curvature (true/default) or along centerline (false)
        @param mode Reference for the s value: driving, heading or route direction. See Position::MoveDirectionMode
        @param updateRoute Consider and update route info (true) or not (false)
        @return >= 0 on success, < 0 on error. For all codes see esmini roadmanager::Position::enum class ReturnCode
        */
        ReturnCode MoveAlongS(double            ds,
                              double            dLaneOffset,
                              double            junctionSelectorAngle,
                              bool              actualDistance,
                              MoveDirectionMode mode,
                              bool              updateRoute,
                              Layer             preferred_layer = LAYER_PERMANENT);

        /**
        Move position along the road network, forward or backward, from the current position
        It will automatically follow connecting lanes between connected roads
        If multiple options (only possible in junctions) it will choose randomly
        @param ds distance to move from current position
        @return 0 if successful, other codes see Position::ReturnCode
        */
        ReturnCode MoveAlongS(double ds, bool actualDistance = true)
        {
            return MoveAlongS(ds, 0.0, -1.0, actualDistance, MoveDirectionMode::HEADING_DIRECTION, true);
        }

        /**
        Retrieve the track/road ID from the position object
        @return track/road ID
        */
        id_t GetTrackId() const;

        /**
        Retrieve the junction ID from the position object
        @return junction ID, -1 if not in a junction
        */
        id_t GetJunctionId() const;

        /**
        Retrieve the lane ID from the position object
        @return lane ID
        */
        int GetLaneId() const;
        /**
        Retrieve the global lane ID from the position object
        @return lane ID
        */
        id_t GetLaneGlobalId() const;

        /**
        Retrieve the layer of the current lane section
        @return The layer (LAYER_PERMANENT or LAYER_TEMPORARY) of the current lane section, LAYER_PERMANENT if undefined
        */
        Layer GetCurrentLaneLayer() const;

        /**
        Check if this position was created with an explicit lane layer attribute
        */
        bool HasExplicitLaneLayer() const
        {
            return has_explicit_lane_layer_;
        }
        Layer GetExplicitLaneLayer() const
        {
            return explicit_lane_layer_;
        }
        void SetExplicitLaneLayer(Layer layer)
        {
            has_explicit_lane_layer_ = true;
            explicit_lane_layer_     = layer;
        }

        /**
        Retrieve a road segment specified by road ID
        @param id road ID as specified in the OpenDRIVE file
        */
        Road *GetRoadById(id_t id) const
        {
            return GetOpenDrive()->GetRoadById(id);
        }

        /**
        Retrieve the s value (distance along the road segment)
        */
        double GetS() const;

        /**
        Retrieve the t value (lateral distance from reference lanem (id=0))
        */
        double GetT() const;

        /**
        Retrieve the offset from current lane
        */
        double GetOffset() const;

        /**
        Retrieve the world coordinate X-value
        */
        double GetX() const;

        /**
        Retrieve the world coordinate Y-value
        */
        double GetY() const;

        /**
        Retrieve the world coordinate Z-value
        */
        double GetZ() const;

        double GetOsiX() const
        {
            return osi_x_;
        }
        double GetOsiY() const
        {
            return osi_y_;
        }
        double GetOsiZ() const
        {
            return osi_z_;
        }

        /**
        Retrieve the world coordinate Z-value relative to road surface
        */
        double GetZRelative() const;

        /**
        Retrieve the road Z-value
        */
        double GetZRoad() const
        {
            return z_road_;
        }

        /**
        Retrieve the road centerline Z-value
        */
        double GetZCenterline() const
        {
            return z_centerline_;
        }

        /**
        Retrieve the road slope (vertical inclination)
        */
        double GetZRoadPrim() const
        {
            return z_roadPrim_;
        }

        /**
        Retrieve the road slope rate of change (vertical bend)
        */
        double GetZRoadPrimPrim() const
        {
            return z_roadPrimPrim_;
        }

        /**
        Retrieve the road rate of change of the road lateral inclination
        */
        double GetRoadSuperElevationPrim() const
        {
            return roadSuperElevationPrim_;
        }

        /**
        Retrieve the world coordinate heading angle (radians)
        */
        double GetH() const;

        /**
        Retrieve the road heading angle (radians)
        */
        double GetHRoad() const
        {
            return h_road_;
        }

        /**
        Retrieve the lane heading as road heading plus contributions from lane width and lane offset
        */
        double GetHOffset() const;

        double GetHOffset(Road *road, LaneSection *lane_section) const;

        /**
        Retrieve the additional pitch as result of super elevation change rate
        */
        double GetPOffset() const;

        /**
        Retrieve the driving direction considering lane ID and rult (lef or right hand traffic)
        Will be either 1 (road direction) or -1 (opposite road direction)
        */
        int GetDrivingDirectionRelativeRoad() const;

        /**
        Retrieve the road heading angle (radians) relative driving direction (lane sign considered)
        */
        double GetHRoadInDrivingDirection() const;

        /**
        Retrieve the heading angle (radians) relative driving direction (lane sign considered)
        */
        double GetHRelativeDrivingDirection() const;

        /**
        Retrieve the relative heading angle (radians)
        */
        double GetHRelative() const;

        /**
        Retrieve the world coordinate pitch angle (radians)
        */
        double GetP() const;

        /**
        Retrieve the road pitch value
        */
        double GetPRoad() const
        {
            return p_road_;
        }

        /**
        Retrieve the relative pitch angle (radians)
        */
        double GetPRelative() const;

        /**
        Retrieve the world coordinate roll angle (radians)
        */
        double GetR() const;

        /**
        Retrieve the road roll value
        */
        double GetRRoad() const
        {
            return r_road_;
        }

        /**
        Retrieve the relative roll angle (radians)
        */
        double GetRRelative() const;

        /**
        Retrieve the road road value, driving direction considered
        */
        double GetRRoadInDrivingDirection() const;

        /**
        Retrieve the road pitch value, driving direction considered
        */
        double GetPRoadInDrivingDirection() const;

        /**
        Retrieve the road curvature at current position
        */
        double GetCurvature() const;

        /**
        Retrieve the speed limit at current position
        */
        double GetSpeedLimit() const;

        /**
        Retrieve the road heading at current position
        */
        double GetRoadH() const;

        /**
        Retrieve the road heading/direction at current position, and in the direction given by current lane
        */
        double GetDrivingDirection() const;

        PositionType GetType() const
        {
            return type_;
        }

        void SetTrackId(id_t trackId)
        {
            track_id_ = trackId;
        }
        void SetLaneId(int laneId)
        {
            lane_id_ = laneId;
        }
        void SetS(double s)
        {
            s_ = s;
        }
        void SetOffset(double offset)
        {
            offset_ = offset;
        }
        void SetT(double t)
        {
            t_ = t;
        }
        void SetOsiXYZ(double x_offset, double y_offset, double z_offset)
        {
            double x_rel, y_rel, z_rel;
            RotateVec3d(this->GetH(), this->GetP(), this->GetR(), x_offset, y_offset, z_offset, x_rel, y_rel, z_rel);
            osi_x_ = this->GetX() + x_rel;
            osi_y_ = this->GetY() + y_rel;
            osi_z_ = this->GetZ() + z_rel;
        }
        void SetX(double x)
        {
            x_ = x;
        }
        void SetY(double y)
        {
            y_ = y;
        }
        void SetVel(double x_vel, double y_vel, double z_vel)
        {
            velX_ = x_vel, velY_ = y_vel, velZ_ = z_vel;
        }
        void SetAcc(double x_acc, double y_acc, double z_acc)
        {
            accX_ = x_acc, accY_ = y_acc, accZ_ = z_acc;
        }
        void SetAngularVel(double h_vel, double p_vel, double r_vel)
        {
            h_rate_ = h_vel, p_rate_ = p_vel, r_rate_ = r_vel;
        }
        void SetAngularAcc(double h_acc, double p_acc, double r_acc)
        {
            h_acc_ = h_acc, p_acc_ = p_acc, r_acc_ = r_acc;
        }
        double GetVelX() const
        {
            return velX_;
        }
        double GetVelY() const
        {
            return velY_;
        }
        double GetVelZ() const
        {
            return velZ_;
        }

        /**
        Get lateral component of velocity in vehicle local coordinate system
        */
        double GetVelLat() const;

        /**
        Get longitudinal component of velocity in vehicle local coordinate system
        */
        double GetVelLong() const;

        /**
        Get lateral and longitudinal component of velocity in vehicle local coordinate system
        This is slightly more effecient than calling GetVelLat and GetVelLong separately
        @param vlat reference parameter returning lateral velocity
        @param vlong reference parameter returning longitudinal velocity
        @return -
        */
        void GetVelLatLong(double &vlat, double &vlong) const;

        /**
        Get lateral component of acceleration in vehicle local coordinate system
        */
        double GetAccLat() const;

        /**
        Get longitudinal component of acceleration in vehicle local coordinate system
        */
        double GetAccLong() const;

        /**
        Get lateral and longitudinal component of acceleration in vehicle local coordinate system
        This is slightly more effecient than calling GetAccLat and GetAccLong separately
        @param alat reference parameter returning lateral acceleration
        @param along reference parameter returning longitudinal acceleration
        @return -
        */
        void GetAccLatLong(double &alat, double &along) const;

        /**
        Get lateral component of velocity in road coordinate system
        */
        double GetVelT() const;

        /**
        Get longitudinal component of velocity in road coordinate system
        */
        double GetVelS() const;

        /**
        Get lateral and longitudinal component of velocity in road coordinate system
        This is slightly more effecient than calling GetVelT and GetVelS separately
        @param vt reference parameter returning lateral velocity
        @param vs reference parameter returning longitudinal velocity
        @return -
        */
        void GetVelTS(double &vt, double &vs) const;

        /**
        Get lateral component of acceleration in road coordinate system
        */
        double GetAccT() const;

        /**
        Get longitudinal component of acceleration in road coordinate system
        */
        double GetAccS() const;

        /**
        Get magnitude of acceleration. Sign indicating direction, accelerating (+) or decelerating (-)
        */
        double GetAcc() const;

        /**
        Get lateral and longitudinal component of acceleration in road coordinate system
        This is slightly more effecient than calling GetAccT and GetAccS separately
        @param at reference parameter returning lateral acceleration
        @param as reference parameter returning longitudinal acceleration
        @return -
        */
        void GetAccTS(double &at, double &as) const;

        double GetAccX() const
        {
            return accX_;
        }
        double GetAccY() const
        {
            return accY_;
        }
        double GetAccZ() const
        {
            return accZ_;
        }
        double GetHRate() const
        {
            return h_rate_;
        }
        double GetPRate() const
        {
            return p_rate_;
        }
        double GetRRate() const
        {
            return r_rate_;
        }
        double GetHAcc() const
        {
            return h_acc_;
        }
        double GetPAcc() const
        {
            return p_acc_;
        }
        double GetRAcc() const
        {
            return r_acc_;
        }

        int GetStatusBitMask() const
        {
            return status_;
        }

        /**
        Set default road alignment for object
        @param type 0=Set (for all explicit set-functions), 1=Update (when object is updated by any controller)
        */
        void SetModeDefault(PosModeType type)
        {
            SetMode(type, GetModeDefault(type));
        }

        /**
        Get default road alignment for object
        @param type 0=Set (for all explicit set-functions), 1=Update (when object is updated by any controller)
        */
        static int GetModeDefault(PosModeType type);

        /**
        Specify if and how position object will align to the road. This variant
        sets specified mode for specified mode type(s).
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param type SET, UPDATE, INIT, ALL. See enum class PosModeType.
        */
        void SetMode(PosModeType type, int mode);

        /**
        Specify if and how position object will align to the road. This variant
        specify type(s) as bitmask, allowing for any combination of SET, UPDATE and/or INIT
        @param mode Bitmask combining values from roadmanager::PosMode enum
        example: To set relative z and absolute roll: (Z_REL | R_ABS) or (7 | 12288) = (7 + 12288) = 12295
        @param type SET, UPDATE, INIT, ALL. See enum class PosModeType.
        */
        void SetModes(int types, int mode);

        /**
        Specify if and how position object will align to the road. This variant
        allows specifying mode as raw bitmask for specified mode type(s).
        @param type SET, UPDATE, INIT, ALL. See enum class PosModeType.
        */
        void SetModeBits(PosModeType type, int bits);

        int GetMode(PosModeType type) const;

        /**
        Specify which lane types the position object snaps to (is aware of)
        @param laneTypes A combination (bitmask) of lane types
        @return -
        */
        void SetSnapLaneTypes(int laneTypeMask)
        {
            snapToLaneTypes_ = laneTypeMask;
        }

        int GetSnapLaneTypes() const
        {
            return snapToLaneTypes_;
        }

        void PrintTrackPos() const;
        void PrintLanePos() const;
        void PrintInertialPos() const;

        void Print() const;
        void PrintXY() const;

        bool IsOffRoad() const;
        bool IsInJunction() const;
        int  GetInLaneType() const;

        /**
        Get the number of roads overlapping the position
        @return Number of roads overlapping the position
        */
        unsigned int GetNumberOfRoadsOverlapping();

        /**
        Get the id of an overlapping road
        @parameter index Index of the total returned by GetNumberOfRoadsOverlapping()
        @return Id of specified overlapping road
        */
        id_t GetOverlappingRoadId(idx_t index) const;

        void ReplaceObjectRefs(const Position *pos1, Position *pos2)
        {
            if (rel_pos_ == pos1)
            {
                rel_pos_ = pos2;
            }
        }

        /**
        Controls whether to keep lane ID regardless of lateral position or snap to closest lane (default)
        @parameter mode True=keep lane False=Snap to closest (default)
        */
        void SetLockOnLane(bool mode)
        {
            lockOnLane_ = mode;
        }

        RouteStrategy GetRouteStrategy() const
        {
            return routeStrategy_;
        }
        void SetRouteStrategy(RouteStrategy rs)
        {
            routeStrategy_ = rs;
        }

        double GetRouteWaypointS() const
        {
            return route_waypoint_s_;
        }

        void SetRouteWaypointS(double s)
        {
            route_waypoint_s_ = s;
        }

        int GetRouteWaypointDir() const
        {
            return route_waypoint_dir_;
        }

        void SetRouteWaypointDir(int dir)
        {
            route_waypoint_dir_ = dir;
            SetHeadingRelative(dir < 0 ? M_PI : 0.0);
        }

        void SetDirectionMode(DirectionMode direction_mode)
        {
            direction_mode_ = direction_mode;
        }

        DirectionMode GetDirectionMode() const
        {
            return direction_mode_;
        }

        bool EvaluateRoadCenterlineZHPR(int mode);

        double EvaluateLaneHeight() const;

        // Relative values
        struct RelativeInfo
        {
            double dx     = 0.0;
            double dy     = 0.0;
            double dz     = 0.0;
            double ds     = 0.0;
            double dt     = 0.0;
            int    dLane  = 0;
            double dsLane = 0.0;
            double offset = 0.0;
            double dh     = 0.0;
            double dp     = 0.0;
            double dr     = 0.0;
        } relative_;

        // route reference
        Route *route_;  // if pointer set, the position corresponds to a point along (s) the route

    protected:
        void       Track2Lane();
        ReturnCode Track2XYZ(int mode);
        void       Lane2Track();
        void       RoadMark2Track();
        /**
        Set position to the border of lane (right border for right lanes, left border for left lanes)
        */
        void                 LaneBoundary2Track();
        double               GetTotalLaneWidthPrim() const;  // use current road and lane section
        double               GetTotalLaneWidthPrim(LaneSection *lane_section) const;
        void                 XYZ2Track(int mode = PosMode::UNDEFINED);
        Position::ReturnCode XYZ2Route(int mode = PosMode::UNDEFINED);
        ReturnCode           SetLongitudinalTrackPos(id_t track_id, double s);

        /**
        Update trajectory position
        @return Non zero return value indicates error of some kind
        */
        int UpdateTrajectoryPos();

        // Control lane belonging
        bool lockOnLane_;  // if true then keep logical lane regardless of lateral position, default false

        // trajectory reference
        RMTrajectory *trajectory_;  // if pointer set, the position corresponds to a point along (s) the trajectory

        // track reference
        id_t   track_id_;
        double s_;             // longitudinal point/distance along the track
        double t_;             // lateral position relative reference line (geometry)
        int    lane_id_;       // lane reference
        double offset_;        // lateral position relative lane given by lane_id
        double h_road_;        // heading of the road
        double h_offset_;      // local heading offset given by lane width
        double h_relative_;    // heading relative to the road (h_ = h_road_ + h_relative_)
        double z_relative_;    // z relative to the road
        double t_trajectory_;  // lateral point/distance along the trajectory
        double curvature_;
        double p_relative_;   // pitch relative to the road (h_ = h_road_ + h_relative_)
        double r_relative_;   // roll relative to the road (h_ = h_road_ + h_relative_)
        int    mode_update_;  // bitmask controlling alignment to road surface and orientation, update operations. See PositionMode enum.
        int    mode_set_;     // bitmask controlling alignment to road surface and orientation, set operations. See PositionMode enum.
        int    mode_init_;    // bitmask controlling alignment to road surface and orientation, initialization. See PositionMode enum.

        Position     *rel_pos_;
        PositionType  type_;
        DirectionMode direction_mode_;

        int snapToLaneTypes_;  // Bitmask of lane types that the position will snap to
        int status_;           // Bitmask of various states, e.g. off_road, end_of_road

        // inertial reference
        double x_;
        double y_;
        double z_;
        double h_;
        double p_;
        double r_;
        double h_rate_;
        double p_rate_;
        double r_rate_;
        double h_acc_;
        double p_acc_;
        double r_acc_;
        double velX_;
        double velY_;
        double velZ_;
        double accX_;
        double accY_;
        double accZ_;
        double z_road_;
        double z_centerline_;
        double p_road_;
        double r_road_;
        double z_roadPrim_;              // the road vertical slope (dz/ds)
        double z_roadPrimPrim_;          // rate of change of the road slope, like the vertical curvature
        double roadSuperElevationPrim_;  // rate of change of the road superelevation/lateral inclination
        double osi_x_;
        double osi_y_;
        double osi_z_;

        double rot_mat_[3][3];       // rotation matrix for final object orientation
        double rot_mat_road_[3][3];  // rotation matrix for road surface at object position

        // keep track for fast incremental updates of the position
        idx_t track_idx_;            // road index
        idx_t lane_idx_;             // lane index
        idx_t roadmark_idx_;         // laneroadmark index
        idx_t roadmarktype_idx_;     // laneroadmark index
        idx_t roadmarkline_idx_;     // laneroadmarkline index
        idx_t lane_section_idx_;     // lane section
        idx_t geometry_idx_;         // index of the segment within the track given by track_idx
        idx_t elevation_idx_;        // index of the current elevation entry
        idx_t super_elevation_idx_;  // index of the current super elevation entry
        idx_t osi_point_idx_;        // index of the current closest OSI road point

        // RouteStrategy for a position, used for waypoints
        RouteStrategy routeStrategy_ = RouteStrategy::SHORTEST;
        double        route_waypoint_s_;    // when used as a route waypoint, this is the s-value along the route
        int           route_waypoint_dir_;  // direction of the route, in terms of road direction, at the waypoint

        // Store roads overlapping position, updated by XYZ2TrackPos()
        std::vector<id_t> overlapping_roads;  // road ids overlapping position evaluated by XYZ2TrackPos()

        // Explicit layer set via LanePosition layer attribute
        bool  has_explicit_lane_layer_ = false;
        Layer explicit_lane_layer_     = LAYER_PERMANENT;
    };

    // A route is a sequence of positions, at least one per road along the route
    class Route
    {
    public:
        Route()
        {
        }

        /**
        Adds a waypoint to the route. One waypoint per road. At most one junction between waypoints.
        @param position A regular position created with road, lane or world coordinates
        @return Non zero return value indicates error of some kind
        */
        int AddWaypoint(Position &position);

        /**
        Calculate direction of waypoint relative road s axis given a reference waypoint for route direction
        @param wp Waypoint position object to update
        @param wp_ref Reference waypoint position to define route direction
        @param successor True if wp is a successor to wp_ref, false if wp is a predecessor
        */
        int CalculcateWPDirWrtWP(Position &wp, const Position &wp_ref, bool successor);

        int ReplaceMinimalWaypoints(std::initializer_list<Position> wps);

        void        setName(const std::string &name);
        std::string getName() const;
        void        setObjName(const std::string &obj_name)
        {
            obj_name_ = obj_name;
        }
        std::string getObjName() const
        {
            return obj_name_;
        }
        double GetLength() const
        {
            return length_;
        }
        void CheckValid();
        bool IsValid() const
        {
            return !invalid_route_;
        }
        bool OnRoute() const
        {
            return on_route_;
        }

        // Current route position data
        // Actual object position might differ, e.g. laneId or even trackId in junctions
        double GetTrackS() const
        {
            return currentPos_.GetS();
        }
        double GetPathS() const
        {
            return path_s_;
        }
        int GetLaneId() const
        {
            return currentPos_.GetLaneId();
        }
        id_t GetTrackId() const
        {
            return currentPos_.GetTrackId();
        }

        /**
        Get waypoint
        @param index Index of the waypoint, omit or set IDX_UNDEFINED for current
        @return Waypoint position object
         */
        const Position *GetWaypoint(idx_t index = IDX_UNDEFINED) const;  // -1 means current
        Road           *GetRoadAtOtherEndOfIncomingRoad(Junction *junction, Road *incoming_road) const;
        Road           *GetRoadAtOtherEndOfConnectingRoad(Road *incoming_road) const;
        Position       *GetCurrentPosition()
        {
            return &currentPos_;
        }

        /**
        Specify route position in terms of a track ID and track S value
        @return Non zero return value indicates error of some kind
        */
        Position::ReturnCode SetTrackS(id_t trackId, double s, bool update_state = true);

        /**
        Move current position forward, or backwards, ds meters along the route
        @param ds Distance to move, negative will move backwards
        @param actualDistance Distance considering lateral offset and curvature (true/default) or along centerline (false)
        @return Non zero return value indicates error of some kind, most likely End Of Route
        */
        Position::ReturnCode MovePathDS(double ds, double *remaining_dist = nullptr, bool update_state = true);

        /**
        Move current position to specified S-value along the route
        @param route_s Distance to move, negative will move backwards
        @return Non zero return value indicates error of some kind, most likely End Of Route
        */
        Position::ReturnCode SetPathS(double s, double *remaining_dist = nullptr, bool update_state = true);

        void CopyFrom(const Route &route)
        {
            *this = route;
        }

        void CopyTo(Route &route) const
        {
            route = *this;
        }

        std::vector<Position> scenario_waypoints_;  // contains waypoints defined in .xosc file
        std::vector<Position> minimal_waypoints_;   // used only for the default controllers
        std::vector<Position> all_waypoints_;       // used for user-defined controllers
        std::string           name_;
        std::string           obj_name_;
        bool                  invalid_route_ = false;
        double                path_s_        = 0.0;
        Position              currentPos_;
        double                length_       = 0.0;
        idx_t                 waypoint_idx_ = IDX_UNDEFINED;
        bool                  on_route_     = false;

    private:
        /**
        Add waypoint and calculate various vaues for later lookup
        @param wp Waypoint position object
        @param scenario_wp True for waypoints explicitly specified in the scenario
        @param route_found Connected to previous waypoint on lane level (no need for lane changes)
        @return 0 if successful, -1 on error
        */
        int AddWaypointInternal(Position &wp, bool scenario_wp, bool route_found);
    };

    // A Road Path is a linked list of road links (road connections or junctions)
    // between a starting position and a target position
    // The path can be calculated automatically
    class RoadPath
    {
    public:
        struct PathNode
        {
            RoadLink        *link       = 0;
            double           dist       = 0.0;
            Road            *fromRoad   = 0;
            int              fromLaneId = 0;
            ContactPointType contactPoint;
            PathNode        *previous  = 0;
            int              direction = 0;
        };

        std::vector<PathNode *> visited_;
        std::vector<PathNode *> unvisited_;
        const Position         *startPos_;
        const Position         *targetPos_;
        int                     direction_;  // direction of path from starting pos. 0==not set, 1==forward, -1==backward
        PathNode               *firstNode_;

        RoadPath(const Position *startPos, const Position *targetPos)
            : startPos_(startPos),
              targetPos_(targetPos),
              direction_(0),
              firstNode_(nullptr){};
        ~RoadPath();

        /**
        Calculate shortest path between starting position and target position,
        using Dijkstra's algorithm https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm
        it also calculates the length of the path, or distance between the positions
        positive distance means that the shortest path was found in forward direction
        negative distance means that the shortest path goes in opposite direction from the heading of the starting position
        @param dist A reference parameter into which the calculated path distance is stored
        @param bothDirections Set to true in order to search also backwards from object
        @param maxDist If set the search along each path branch will terminate after reaching this distance
        @return 0 on success, -1 on failure e.g. path not found
        */
        int Calculate(double &dist, bool bothDirections = true, double maxDist = LARGE_NUMBER);

    private:
        bool CheckRoad(Road *checkRoad, RoadPath::PathNode *srcNode, Road *fromRoad, int fromLaneId);
    };

    class PolyLineBase
    {
    public:
        enum class InterpolationMode
        {
            INTERPOLATE_NONE    = 0,
            INTERPOLATE_SEGMENT = 1,
            INTERPOLATE_CORNER  = 2
        };

        enum class GhostTrailReturnCode
        {
            GHOST_TRAIL_OK          = 0,   // success
            GHOST_TRAIL_ERROR       = -1,  // generic error
            GHOST_TRAIL_NO_VERTICES = -2,  // ghost trail trajectory has no vertices
            GHOST_TRAIL_TIME_PRIOR  = -3,  // given time < first timestamp in trajectory, snapped to start of trajectory
            GHOST_TRAIL_TIME_PAST   = -4,  // given time > last timestamp in trajectory, snapped to end of trajectory
            GHOST_TRAIL_DIST_PAST   = -5,  // given distance > last vertex in trajectory, snapped to end of trajectory
        };

        PolyLineBase()
        {
        }

        /**
         * Add vertex
         * @param v Vertex to add. Set s=std::nan("") to have s value automatically calculated.
         */
        void AddVertex(TrajVertex v);

        void reset()
        {
            length_ = 0.0;
        }

        /**
         * Evaluate and return position along the polyline, allow specifying start index for segment lookup
         * @param s Distance along the polyline
         * @param pos Return trajectory position info including position, heading, speed. See TrajVertex type.
         * @param startAtIndex If >= 0 start search at this index, -1 use cached value
         * @return Index of the segment corresponding to given s, IDX_UNDEFINED on error
         */
        idx_t Evaluate(double s, TrajVertex &pos, idx_t startAtIndex);

        /**
         * Evaluate and return position along the polyline
         * @param s Distance along the polyline
         * @param pos Trajectory position info including position, heading, speed. See TrajVertex type.
         * @return Index of the segment corresponding to given s, IDX_UNDEFINED on error
         */
        idx_t Evaluate(double s, TrajVertex &pos);

        /**
         * Evaluate position along the polyline, result registered internally only
         * @param s Distance along the polyline
         * @return Index of the segment corresponding to given s, IDX_UNDEFINED on error
         */
        idx_t Evaluate(double s);

        /**
         * Find closest point on the polyline to given XY position
         * @param xin X coordinate of the point
         * @param yin Y coordinate of the point
         * @param pos Out: trajectory position info including position, heading, speed. See TrajVertex type.
         * @param index Out: Returns the index matched trajectory segment
         * @param startAtIndex Start searching from this vertex, typically cached value for incremental search, or 0 for global search
         * @return 0 if successful, < 0 see GhostTrailReturnCode enum for error/information codes
         */
        int FindClosestPoint(double xin, double yin, TrajVertex &pos, idx_t &index, idx_t startAtIndex = 0);

        /**
         * Get ghost state at a distance ahead
         * @param s_start Start looking along trail from this s value
         * @param distance Distance ahead from start s to look for the ghost state
         * @param pos Out: trajectory position info including position, heading, speed. See TrajVertex type.
         * @param index Out: Returns the index matched trajectory segment
         * @param startAtIndex Start searching from this vertex, typically cached value for incremental search, or 0 for global search         *
         * @return 0 if successful, < 0 see GhostTrailReturnCode enum for error/information codes
         */
        int FindPointAhead(double s_start, double distance, TrajVertex &pos, idx_t &index, idx_t startAtIndex = 0);

        /**
         * Get ghost state at a point in time
         * @param time Simulation time (subtracting headstart time, i.e. time=0 gives the initial state)
         * @param pos Trajectory position info including position, heading, speed. See TrajVertex type.
         * @param index In: If >= 0 start search at given index. Out: Returns the index of matching trajectory segment, -1 on error
         */
        int FindPointAtTime(double time, TrajVertex &pos, idx_t &index);

        /**
         * Get ghost state at a point in time
         * @param time Time offset from first timestamp
         * @param pos Returns state including position, heading, speed. See TrajVertex type.
         * @param index In: If >= 0 start search at given index. Out: Returns the index of matching trajectory segment, -1 on error
         */
        int FindPointAtTimeRelative(double time, TrajVertex &pos, idx_t &index);

        unsigned int GetNumberOfVertices() const
        {
            return static_cast<unsigned int>(vertex_.size());
        }
        std::vector<TrajVertex> &GetVertices();
        TrajVertex              *GetCurrentVertex();
        void                     Reset(bool clear_vertices);
        void                     SetInterpolationMode(InterpolationMode mode);

        /**
         * Get s value for given time value
         * @param time Time offset from first timestamp
         * @param s Return s value
         * @param index If >= 0, start search from this index (-1 use cached value), returns index of matching trajectory segment
         * @return 0 if successful, < 0 see GhostTrailReturnCode enum for error/information codes
         */
        GhostTrailReturnCode Time2S(double time, double &s, idx_t &index) const;

        std::vector<TrajVertex> vertex_;
        idx_t                   current_index_ = 0;
        TrajVertex              current_val_;
        double                  length_             = 0.0;
        InterpolationMode       interpolation_mode_ = InterpolationMode::INTERPOLATE_NONE;

    protected:
        int EvaluateSegmentByLocalS(idx_t i, double local_s, TrajVertex &pos);
    };

    // Trajectory stuff
    class Shape
    {
    public:
        typedef enum
        {
            POLYLINE,
            CLOTHOID,
            CLOTHOID_SPLINE,
            NURBS,
            SHAPE_TYPE_UNDEFINED
        } ShapeType;

        typedef enum
        {
            TRAJ_PARAM_TYPE_S,
            TRAJ_PARAM_TYPE_TIME
        } TrajectoryParamType;

        Shape()
        {
        }

        Shape(ShapeType type)
        {
            type_ = type;
        }
        virtual ~Shape()      = default;
        virtual Shape *Copy() = 0;
        virtual int    Evaluate(double p, TrajectoryParamType ptype, TrajVertex &pos)
        {
            (void)p;
            (void)ptype;
            (void)pos;

            return -1;
        };

        virtual int Evaluate(double p, TrajectoryParamType ptype)
        {
            (void)p;
            (void)ptype;

            return -1;
        };

        int Evaluate()
        {
            return Evaluate(current_val_.s, Shape::TRAJ_PARAM_TYPE_S);
        };

        virtual void CalculatePolyLine()
        {
        }

        /**
        Find point on shape closest to provided point
        @param xin X coordinate of input position
        @param yin Y coordinate of input position
        @param pos Output parameter: Closest trajectory position
        @param index Output parameter: Index of closest underlying polyline segment, can be used as start index in next call
        @param startAtIndex: != ID_UNDEFINED or == 0: Search global minimum along the whole path, else look for local minimum around this
        index.
        @return 0 if successful, else -1 indicating error, e.g. empty shape
        */
        virtual int FindClosestPoint(double xin, double yin, TrajVertex &pos, idx_t &index, idx_t startAtIndex = 0);

        virtual double GetLength()
        {
            return 0.0;
        }
        virtual double GetStartTime()
        {
            return 0.0;
        }
        virtual double GetDuration()
        {
            return 0.0;
        }

        virtual bool IsHSetExplicitly() = 0;

        ShapeType     type_           = SHAPE_TYPE_UNDEFINED;
        FollowingMode following_mode_ = FollowingMode::POSITION;
        double        initial_speed_  = 0.0;
        PolyLineBase  pline_;  // approximation of shape, used for calculations and visualization
        TrajVertex    current_val_;
    };

    class PolyLineShape : public Shape
    {
    public:
        class Vertex
        {
        public:
            Vertex(Position *pos, double time) : pos_(pos), time_(time)
            {
            }
            Position *pos_;
            double    time_;
        };

        PolyLineShape() : Shape(ShapeType::POLYLINE)
        {
        }
        ~PolyLineShape();

        bool   VerticesUnique(const Vertex &a, const Vertex &b, double dist_threshold, double heading_threshold) const;
        void   AddVertex(Position *pos, double time);
        void   FinalizeVertices();
        int    Evaluate(double p, TrajectoryParamType ptype, TrajVertex &pos);
        int    Evaluate(double p, TrajectoryParamType ptype);
        void   CalculatePolyLine() override;
        double GetLength()
        {
            return pline_.length_;
        }
        Shape *Copy();
        double GetStartTime();
        double GetDuration();
        bool   IsHSetExplicitly();

        std::vector<Vertex> vertex_;
    };

    class ClothoidShape : public Shape
    {
    public:
        ClothoidShape(roadmanager::Position pos, double curv, double curvPrime, double len, double tStart, double tEnd);
        ~ClothoidShape() = default;
        int    Evaluate(double p, TrajectoryParamType ptype, TrajVertex &pos);
        int    Evaluate(double p, TrajectoryParamType ptype);
        int    EvaluateInternal(double s, TrajVertex &pos) const;
        void   CalculatePolyLine() override;
        double GetLength()
        {
            return spiral_.GetLength();
        }
        double GetStartTime();
        double GetDuration();
        Shape *Copy();
        bool   IsHSetExplicitly();

        Position            pos_;
        roadmanager::Spiral spiral_;  // make use of the OpenDRIVE clothoid definition
        double              t_start_;
        double              t_end_;
    };

    class ClothoidSplineShape : public Shape
    {
    public:
        struct Motion
        {
            double speed                   = 0.0;
            double acceleration            = 0.0;
            double middle_speed            = 0.0;
            double middle_acceleration     = 0.0;
            double standstill_duration     = 0.0;
            double segment_progress        = 0.0;
            double segment_length          = 0.0;
            bool   has_speed               = false;
            bool   has_acceleration        = false;
            bool   has_middle_speed        = false;
            bool   has_middle_acceleration = false;
        };

        class Segment
        {
        public:
            Segment(Position *posStart, double curvStart, double curvEnd, double length, double h_offset, double time, Motion motion)
                : curvStart_(curvStart),
                  curvEnd_(curvEnd),
                  length_(length),
                  h_offset_(h_offset),
                  time_(time),
                  motion_(motion)
            {
                if (posStart != nullptr)
                {
                    posStart_ = new Position(*posStart);
                }
                else
                {
                    posStart_ = nullptr;
                }
            }

            Segment(const Segment &other)
            {
                if (other.posStart_ != nullptr)
                {
                    posStart_ = new Position(*other.posStart_);
                }
                else
                {
                    posStart_ = nullptr;
                }
                posEnd_    = other.posEnd_;
                curvStart_ = other.curvStart_;
                curvEnd_   = other.curvEnd_;
                length_    = other.length_;
                h_offset_  = other.h_offset_;
                time_      = other.time_;
                motion_    = other.motion_;
            }
            ~Segment()
            {
                if (posStart_ != nullptr)
                {
                    posStart_->DeleteTrajectory();
                    delete posStart_;
                    posStart_ = nullptr;
                }
            }
            Segment &operator=(const Segment &) = delete;

            Position *posStart_;
            Position  posEnd_;
            double    curvStart_;
            double    curvEnd_;
            double    length_;
            double    h_offset_;
            double    time_;
            Motion    motion_;
        };

        ClothoidSplineShape() : Shape(ShapeType::CLOTHOID_SPLINE)
        {
        }
        ~ClothoidSplineShape();

        void AddSegment(Position *posStart, double curvStart, double curvEnd, double length, double h_offset, double time, Motion motion);
        void SetMotionEnd(Motion motion);
        bool HasMotion() const
        {
            return has_motion_;
        }
        int GetCurrentMotionSegment() const
        {
            return current_motion_segment_;
        }
        Motion GetCurrentMotion() const
        {
            return current_motion_;
        }
        int    Evaluate(double p, TrajectoryParamType ptype, TrajVertex &pos);
        int    Evaluate(double p, TrajectoryParamType ptype);
        int    EvaluateInternal(double s, idx_t segment_idx, TrajVertex &pos);
        void   CalculatePolyLine();
        double GetLength()
        {
            return length_;
        }
        double GetStartTime();
        double GetDuration();
        double GetEndTime() const
        {
            return time_end_;
        }
        void SetEndTime(double time)
        {
            time_end_ = time;
        }
        void Freeze(Position *ref_pos);
        int  GetNumberOfSegments() const
        {
            return static_cast<int>(segments_.size());
        }
        bool   IsHSetExplicitly();
        Shape *Copy();

    private:
        std::vector<Segment>             segments_;
        std::vector<roadmanager::Spiral> spirals_;  // make use of the OpenDRIVE clothoid definition
        double                           length_   = 0.0;
        double                           time_end_ = 0.0;
        Motion                           motion_end_;
        Motion                           current_motion_;
        int                              current_motion_segment_ = -1;
        bool                             has_motion_             = false;
        bool                             has_motion_end_         = false;
    };

    /**
            This nurbs implementation is strongly inspired by the "Nurbs Curve Example" at:
            https://nccastaff.bournemouth.ac.uk/jmacey/OldWeb/RobTheBloke/www/opengl_programming.html
    */
    class NurbsShape : public Shape
    {
        class ControlPoint
        {
        public:
            Position pos_;
            double   time_;
            double   weight_;
            double   t_;

            ControlPoint(Position pos, double time, double weight) : pos_(pos), time_(time), weight_(weight)
            {
            }

            ~ControlPoint();
        };

    public:
        NurbsShape(unsigned int order) : Shape(ShapeType::NURBS), order_(order)
        {
        }

        ~NurbsShape();

        void   AddControlPoint(Position pos, double time, double weight);
        void   AddKnots(std::vector<double> knots);
        int    Evaluate(double p, TrajectoryParamType ptype, TrajVertex &pos);
        int    Evaluate(double p, TrajectoryParamType ptype);
        int    EvaluateInternal(double t, TrajVertex &pos);
        double EvaluateTrueHeading(double s);

        unsigned int              order_;
        std::vector<ControlPoint> ctrlPoint_;
        std::vector<double>       knot_;
        std::vector<double>       d_;           // used for temporary storage of CoxDeBoor weigthed control points
        std::vector<double>       dPeakT_;      // used for storage of at what t value the corresponding ctrlPoint contribution peaks
        std::vector<double>       dPeakValue_;  // used for storage of at what t value the corresponding ctrlPoint contribution peaks

        void   CalculatePolyLine() override;
        double GetLength()
        {
            return length_;
        }
        double GetStartTime();
        double GetDuration();
        bool   IsHSetExplicitly();
        Shape *Copy();

    private:
        double CoxDeBoor(double x, idx_t i, idx_t k, const std::vector<double> &t);
        double length_ = 0.0;
    };

    class RMTrajectory
    {
    public:
        RMTrajectory() : closed_(false)
        {
        }

        ~RMTrajectory();

        void   Freeze(FollowingMode following_mode, double current_speed, Position *ref_pos = nullptr);
        double GetLength()
        {
            return shape_->GetLength();
        }
        double                      GetTime() const;
        double                      GetSpeed() const;
        ClothoidSplineShape::Motion GetMotion() const;
        int                         GetMotionSegment() const;
        bool                        HasMotion() const;
        int                         GetPosMode() const;
        double                      GetS() const;
        void                        SetS(double s, bool evaluate = true);
        double                      GetStartTime();
        double                      GetDuration();
        double                      GetHTrue() const;
        bool                        IsHSetExplicitly();
        double                      GetH() const;
        void                        Evaluate();  // evaluate for current s-value
        RMTrajectory               *Copy();

        Shape      *shape_;
        std::string name_;
        bool        closed_;
    };

}  // namespace roadmanager

#endif  // OPENDRIVE_HH_
