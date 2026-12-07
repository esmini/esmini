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

#include "EnumConfig.hpp"

#include <vector>
#include <random>
#include <fstream>
#include <string>
#define _USE_MATH_DEFINES
#include <math.h>
#include <condition_variable>
#include <cstring>
#include <map>
#include <unordered_map>
#include <algorithm>

#ifndef _WIN32
#include <inttypes.h>
typedef int64_t __int64;
#else
#include <sdkddkver.h>
#endif

#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7)
#define snprintf _snprintf
#endif

#ifdef _WIN32
#define __FILENAME__ (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__)
#else
#define __FILENAME__ (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)
#endif

using id_t  = uint32_t;
using idx_t = uint32_t;

#define ID_UNDEFINED                  0xffffffff
#define ID_MAX                        0xfffffffe
#define IDX_UNDEFINED                 0xffffffff
#define IDX_MAX                       0xfffffffe
#define SMALL_NUMBER                  (1E-6)
#define LARGE_NUMBER                  (1E+10)
#define LARGE_NUMBER_INT              (0x7fffffff)  // largest signed 32 bit integer number
#define SIGN(X)                       ((X < 0) ? -1 : 1)
#define MAX(x, y)                     ((y) > (x) ? (y) : (x))
#define MIN(x, y)                     ((y) < (x) ? (y) : (x))
#define MAX_MAG(x, y)                 (fabs(y) > fabs(x) ? (y) : (x))
#define MIN_MAG(x, y)                 (fabs(y) < fabs(x) ? (y) : (x))
#define ABS_LIMIT(x, y)               (abs(x) > abs(y) ? (SIGN(x) * abs(y)) : x)  // limit abs value but keep sign
#define ABS_FLOOR(x, y)               (abs(x) < abs(y) ? (SIGN(x) * abs(y)) : x)  // limit abs value but keep sign
#define CLAMP(x, lo, hi)              MIN(hi, MAX(lo, x))
#define AVOID_ZERO(x)                 (SIGN(x) * MAX(SMALL_NUMBER, fabs(x)))
#define NEAR_ZERO(x)                  (abs(x) < SMALL_NUMBER)
#define NEAR_NUMBERS(x, y)            (abs((x) - (y)) < SMALL_NUMBER)
#define IS_IN_SPAN(x, y, z)           ((x) >= (y) && (x) <= (z))
#define OSI_MAX_LONGITUDINAL_DISTANCE 50
#define OSI_MAX_LATERAL_DEVIATION     0.05
#define OSI_TIMESTAMP_UNDEFINED       0xffffffffffffffff
#define LOG_FILENAME                  "log.txt"
#define ODRVIEWER_LOG_FILENAME        "odrviewer_log.txt"
#define REPLAYER_LOG_FILENAME         "replayer_log.txt"
#define DAT_FILENAME                  "sim.dat"
#define GHOST_TRAIL_SAMPLE_TIME       0.2  // default value, can be overridden by ghost_trail_dt option
#define LOGICAL_OR(X, Y)              ((X || Y) && !(X && Y))
#define MAX_INTENSITY_LUM             (12E+3)

const std::string      CONFIG_FILE_OPTION_NAME  = "config_file_path";
const std::string      DEFAULT_CONFIG_FILE      = "config.yml";
constexpr double       TwoPi                    = 2.0 * M_PI;
constexpr unsigned int DEFAULT_RESAMPLING_COUNT = 1000;

// Time functions
__int64 SE_getSystemTimeMilliseconds();           // get systemtime in ms
void    SE_sleepMilliseconds(unsigned int msec);  // sleep msec
double  SE_getSimTimeStep(__int64& time_stamp, double min_time_step, double max_time_step);

// Useful types
enum class KeyType  // copy key enums from OSG GUIEventAdapter
{
    KEY_Left   = 0xFF51, /* Left arrow */
    KEY_Up     = 0xFF52, /* Up arrow */
    KEY_Right  = 0xFF53, /* Right arrow */
    KEY_Down   = 0xFF54, /* Down arrow */
    KEY_Space  = 0x20,   /* Space */
    KEY_Return = 0xFF0D, /* Return, enter */
    KEY_Escape = 0xFF1B, /* Escape */

    // Mod key types
    KEY_Shift_L   = 0xFFE1, /* Left shift */
    KEY_Shift_R   = 0xFFE2, /* Right shift */
    KEY_Control_L = 0xFFE3, /* Left control */
    KEY_Control_R = 0xFFE4, /* Right control */
    KEY_Alt_L     = 0xFFE9, /* Left alt */
    KEY_Alt_R     = 0xFFEA, /* Right alt */

};

enum class ModKeyMask
{
    MODKEY_LEFT_SHIFT  = 0x0001,
    MODKEY_RIGHT_SHIFT = 0x0002,
    MODKEY_LEFT_CTRL   = 0x0004,
    MODKEY_RIGHT_CTRL  = 0x0008,
    MODKEY_LEFT_ALT    = 0x0010,
    MODKEY_RIGHT_ALT   = 0x0020,
    MODKEY_CTRL        = (MODKEY_LEFT_CTRL | MODKEY_RIGHT_CTRL),
    MODKEY_SHIFT       = (MODKEY_LEFT_SHIFT | MODKEY_RIGHT_SHIFT),
    MODKEY_ALT         = (MODKEY_LEFT_ALT | MODKEY_RIGHT_ALT),
};

enum class ControlDomains
{
    DOMAIN_LONG  = 0,
    DOMAIN_LAT   = 1,
    DOMAIN_LIGHT = 2,
    DOMAIN_ANIM  = 3,
    COUNT        = 4
};

enum class ControlDomainMasks
{
    DOMAIN_MASK_NONE         = 0,
    DOMAIN_MASK_LONG         = 1,
    DOMAIN_MASK_LAT          = 1 << 1,
    DOMAIN_MASK_LIGHT        = 1 << 2,
    DOMAIN_MASK_ANIM         = 1 << 3,
    DOMAIN_MASK_LAT_AND_LONG = DOMAIN_MASK_LAT | DOMAIN_MASK_LONG,                                         // = 3 (1+2)
    DOMAIN_MASK_ALL          = DOMAIN_MASK_LAT | DOMAIN_MASK_LONG | DOMAIN_MASK_LIGHT | DOMAIN_MASK_ANIM,  // = 15 (1+2+4+8)
};

enum class ControlOperationMode
{
    MODE_NONE     = 0,  // Controller not available or it is not active
    MODE_OVERRIDE = 1,  // Actions from the scenario are not applied, default
    MODE_ADDITIVE = 2,  // Actions from the scenario are applied
};

enum class ControlActivationMode
{
    UNDEFINED = 0,
    OFF       = 1,
    ON        = 2
};

enum class EntityScaleMode
{
    NONE,
    BB_TO_MODEL,  // Scale bounding box to 3D model
    MODEL_TO_BB,  // Scale 3D model to specified or generated bounding box
    UNDEFINED
};

enum class FollowingMode
{
    FOLLOW,
    POSITION
};

std::string        ControlDomainMask2Str(unsigned int domain_mask);
std::string        ControlDomain2Str(ControlDomains domain);
ControlDomainMasks ControlDomain2DomainMask(ControlDomains domain);

enum class PixelFormat
{
    UNSPECIFIED = 0,
    RGB         = 0x1907,  // GL_RGB
    BGR         = 0x80E0   // GL_BGR
};

struct OffScreenImage
{
    int            width;
    int            height;
    int            pixelSize;
    int            pixelFormat;  // According to enum class PixelFormat
    unsigned char* data;
};

enum class GhostMode
{
    NORMAL,
    RESTART,    // the frame ghost is requested to restart
    RESTARTING  // ghost restart is ongoing, including the final restart timestep
};

class SE_Color
{
public:
    enum class Color
    {
        UNDEFINED,
        BLACK,
        BLUE,
        GREEN,
        ORANGE,
        RED,
        VIOLET,
        WHITE,
        YELLOW,
        DARK_GRAY,
        GRAY,
        LIGHT_GRAY,
        COUNT  // Number of colors defined
    };

    static const float                        rgb_values_[static_cast<size_t>(Color::COUNT)][3];
    static const std::map<std::string, Color> str2enum_;
    static const std::string                  color_strings_[static_cast<size_t>(Color::COUNT)];

    static Color              ColorStr2Idx(std::string color_str);
    static const std::string& ColorIdx2Str(Color color_idx);
    static const float (&ColorStr2RBG(std::string color_str))[3];
    static const float (&Color2RBG(Color color_enum))[3];
};

struct ObjectPositionStructDat
{
    double x;
    double y;
    double z;
    double h;
    double p;
    double r;
    id_t   roadId;
    int    laneId;
    double offset;
    double t;
    double s;
};

struct SE_Point2D
{
    double x;
    double y;
};

struct Rgb
{
    double r;
    double g;
    double b;
};

class SE_Vector
{
public:
    SE_Vector() : x_(0.0), y_(0.0)
    {
    }
    SE_Vector(double x, double y) : x_(x), y_(y)
    {
    }

    void SetX(double x)
    {
        x_ = x;
    }
    void SetY(double y)
    {
        y_ = y;
    }
    void Set(double x, double y)
    {
        x_ = x, y_ = y;
    }

    SE_Vector operator+(SE_Vector const& p) const
    {
        SE_Vector res;
        res.x_ = x_ + p.x_;
        res.y_ = y_ + p.y_;
        return res;
    }

    SE_Vector operator-(SE_Vector const& p) const
    {
        SE_Vector res;
        res.x_ = x_ - p.x_;
        res.y_ = y_ - p.y_;
        return res;
    }

    SE_Vector operator*(double const& s) const
    {
        SE_Vector res;
        res.x_ = x_ * s;
        res.y_ = y_ * s;
        return res;
    }

    SE_Vector operator/(double const& s) const
    {
        SE_Vector res;
        res.x_ = x_ / MAX(SMALL_NUMBER, s);
        res.y_ = y_ / MAX(SMALL_NUMBER, s);
        return res;
    }

    SE_Vector& operator+=(SE_Vector const& p)
    {
        this->x_ += p.x_;
        this->y_ += p.y_;
        return *this;
    }

    SE_Vector& operator-=(SE_Vector const& p)
    {
        this->x_ -= p.x_;
        this->y_ -= p.y_;
        return *this;
    }

    SE_Vector Rotate(double angle) const
    {
        SE_Vector res;
        res.x_ = x_ * cos(angle) - y_ * sin(angle);
        res.y_ = x_ * sin(angle) + y_ * cos(angle);
        return res;
    }

    double Dot(const SE_Vector& corner) const
    {
        return x_ * corner.x_ + y_ * corner.y_;
    }

    double Cross(const SE_Vector& vec) const
    {
        return x_ * vec.y_ - vec.x_ * y_;
    }

    double GetLength()
    {
        double l2 = x_ * x_ + y_ * y_;
        if (l2 > SMALL_NUMBER)
        {
            return sqrt(l2);
        }

        return 0.0;
    }

    void SetLength(double length)
    {
        double current_length = GetLength();
        if (current_length > SMALL_NUMBER)
        {
            x_ *= length / current_length;
            y_ *= length / current_length;
        }
        else
        {
            x_ = 0.0;
            y_ = 0.0;
        }
    }

    void Normalize()
    {
        double len = GetLength();
        if (len < SMALL_NUMBER)
        {
            len = SMALL_NUMBER;
        }
        x_ = x_ / len;
        y_ = y_ / len;
    }

    double x() const
    {
        return x_;
    }
    double y() const
    {
        return y_;
    }

private:
    double x_;
    double y_;
};

// Useful operations
class SE_Options;  // forward declaration
// if user has requested for help menu or version information then print it and return 1 for help, 2 for version, 3 for both
// else return 0
int OnRequestShowHelpOrVersion(int argc, char** argv, SE_Options& opt);

/**
    Get the rev of the currently compiled esmini
*/
const char* esmini_git_rev(void);

/**
    Convert hex (#RRGGBB) to rgb color ([0.0,1.0], [0.0,1.0], [0.0,1.0]).
 */
Rgb HexToDouble(const std::string& hex);

/**
    Increments a counter to keep ID's unique and global.
 */
id_t GetNewGlobalId();

/**
    Resets the global ID counter
*/
void ResetGlobalIdCounter();

/**
    Get/set the global ID counter, i.e. the next ID to be returned by GetNewGlobalId()
*/
id_t GetGlobalIdCounter();
void SetGlobalIdCounter(id_t value);

// Displays OSG options on the command prompt
void PrintOSGUsage();

// Function to get the executable's/library's disk path
std::string GetDefaultPath();

/**
        Concatenate a directory path and a file path
*/
std::string CombineDirectoryPathAndFilepath(std::string dir_path, std::string file_path);

/**
        Rename a file, rejecting an existing destination. Logs errors and returns false on failure.
*/
bool RenameFile(const std::string& source, const std::string& destination);

/**
        Resolve file path by searching in given directories and added paths
        @param file_path File to locate, can be just filename or path
        @param dirs Directories to search in
        @param label Message label, e.g. type of file, to show in log messages
        @param found Reference parameter, set to true if file found, else false
        Returns resolved path to located file if found, else given file_path
 */
std::string LocateFile(const std::string&              file_path,
                       const std::vector<std::string>& dirs,
                       const std::string&              label,
                       bool&                           found,
                       bool                            log_not_found = true);

/**
        Retrieve the angle of a vector
*/
double GetAngleOfVector(double x, double y);

/**
        Retrieve the absolute value of difference between two angles (angle1 - angle2)
*/
double GetAbsAngleDifference(double angle1, double angle2);

/**
        Retrieve the sum of two angles
*/
double GetAngleSum(double angle1, double angle2);

/**
        Retrieve the angle in the interval [0, 2xPI]
*/
double GetAngleInInterval2PI(double angle);

/**
        Retrieve the angle in the interval [-PI, PI]
*/
double GetAngleInIntervalMinusPIPlusPI(double angle);

/**
        Retrieve difference between two angles
*/
double GetAngleDifference(double angle1, double angle2);

/**
        This function checks if the angle is in quad 1 or 4, i.e. not in range [pi/2, 3pi/3]
*/
bool IsAngleForward(double teta);

double GetCrossProduct3DMagnitude(double x1, double y1, double z1, double x2, double y2, double z2);

int GetCrossProduct3D(double x1, double y1, double z1, double x2, double y2, double z2, double& x, double& y, double& z);

/**
        Retrieve the cross product of two vectors where z=0
*/
double GetCrossProduct2D(double x1, double y1, double x2, double y2);

/**
        Retrieve the dot product of two vectors where z=0
*/
double GetDotProduct2D(double x1, double y1, double x2, double y2);

/**
        Retrieve the signed relative angle [-pi,pi] between two 2D vectors of any length
        treating the first vector as pivot/temporary x-axis
*/
double GetSignedAngleBetweenVectors(double x1, double y1, double x2, double y2);

/**
        Retrieve absolute relative angle [0,pi] between two 2D vectors of any length
        treating the first vector as pivot/temporary x-axis
*/
double GetAngleBetweenVectors(double x1, double y1, double x2, double y2);

double GetDotProduct3D(double x1, double y1, double z1, double x2, double y2, double z2);

/**
        Retrieve the intersection between two line segments/vectors a and b
        if found, x3 and x4 is the intersection point
        returns 0 if intersection exists, else -1
        Note: does not (yet) calculate whether point is within one of the line segments or not
*/
int GetIntersectionOfTwoLineSegments(double  ax1,
                                     double  ay1,
                                     double  ax2,
                                     double  ay2,
                                     double  bx1,
                                     double  by1,
                                     double  bx2,
                                     double  by2,
                                     double& x3,
                                     double& y3);

/**
        This function calculates any intersection points between a line and a circle.
        Returns nr of intersections found.

        @param p0 first point of line
        @param p1 second point of line
        @param cc center of circle
        @param cr radius of circle
        @param i0 first intersection point (if exists)
        @param i1 second intersection point (if exists)
        @return Number of intersections found (0, 1 or 2)
 */
int GetIntersectionsOfLineAndCircle(const double (&p0)[2],
                                    const double (&p1)[2],
                                    const double (&cc)[2],
                                    const double cr,
                                    double (&i0)[2],
                                    double (&i1)[2]);

/**
        Calculate distance between two 2D points
*/
double PointDistance2D(double x0, double y0, double x1, double y1);

/**
        Calculate (shortest) distance between a point to a line, in 2D
        Inspiration: https://www.geeksforgeeks.org/shortest-distance-between-a-line-and-a-point-in-a-3-d-plane/
        But modified so that negtive distance means point is on right side of the line and vice versa
        @param px X-coordinate of the point
        @param py Y-coordinate of the point
        @param lx0 X-coordinate of the first endpoint of the line
        @param ly0 Y-coordinate of the first endpoint of the line
        @param lx1 X-coordinate of the second endpoint of the line
        @param ly1 Y-coordinate of the second endpoint of the line
        @return Signed distance (negative on the right, positive to the left)
*/
double PointToLineDistance2DSigned(double px, double py, double lx0, double ly0, double lx1, double ly1);

/**
        Calculate (shortest) distance between a point to a line, in 2D
        Inspiration: https://www.geeksforgeeks.org/shortest-distance-between-a-line-and-a-point-in-a-3-d-plane/
        But modified so that negtive distance means point is on right side of the line and vice versa
        @param px X-coordinate of the point
        @param py Y-coordinate of the point
        @param pz Z-coordinate of the point
        @param lx0 X-coordinate of the first endpoint of the line
        @param ly0 Y-coordinate of the first endpoint of the line
        @param ly1 Z-coordinate of the first endpoint of the line
        @param lx1 X-coordinate of the second endpoint of the line
        @param ly1 Y-coordinate of the second endpoint of the line
        @param lz1 Z-coordinate of the second endpoint of the line
        @return Signed distance (negative on the right, positive to the left)
*/
double PointToLineDistance3DSigned(double px, double py, double pz, double lx0, double ly0, double lz0, double lx1, double ly1, double lz1);

/**
        Calculate distance between two 2D points, return square value - avoiding square root operation
*/
double PointSquareDistance2D(double x0, double y0, double x1, double y1);

/**
        Project a 2D point on a 2D line (specified start- and endpoint)
        Project a 2D point on a 2D vector (from origin to specified point)
        @param x X coordinate of point
        @param y Y coordinate of point
        @param vx1 X coordinate of line start point
        @param vy1 Y coordinate of line start point
        @param vx2 X coordinate of line end point
        @param vy2 Y coordinate of line end point
        @param px X coordinate of projected point (reference parameter)
        @param py Y coordinate of projected point (reference parameter)
        @return 0 if point could be projected on infinite line, else -1 (no line, input points identical)
*/
int ProjectPointOnLine2D(double x, double y, double vx1, double vy1, double vx2, double vy2, double& px, double& py);

/**
        Project a 2D point on a 2D vector (from origin to specified point)
        @param x0 X coordinate of point
        @param y0 Y coordinate of point
        @param x1 X coordinate of vector
        @param y1 Y coordinate of vector
        @param px X coordinate of projected point (reference parameter)
        @param py Y coordinate of projected point (reference parameter)
*/
void ProjectPointOnVector2D(double x0, double y0, double x1, double y1, double& px, double& py);

/**
        Project a 2D point on a 2D vector (from origin to specified point). Return signed length of resultant.
        @param x0 X coordinate of point
        @param y0 Y coordinate of point
        @param x1 X coordinate of vector
        @param y1 Y coordinate of vector
        @param px X coordinate of projected point (reference parameter)
        @param py Y coordinate of projected point (reference parameter)
        @return Length of projected point relative given vector, negative if opposite direction
*/
double ProjectPointOnVector2DSignedLength(double x0, double y0, double x1, double y1, double& px, double& py);

/**
        Check whether projected point is in area formed by the two given vectors
        @param p Point to check
        @param l0p0 First point of the first vector
        @param l0p1 Second point of the first vector
        @param l1p0 First point of the second vector
        @param l1p1 Second point of the second vector
        @param sNorm Reference parameter will contain normalized s value (0:1) in case of point inside the area, positive
        if the point is on the right hemisphere from the first vector, else negative. If point is not between vectors
        the distance to closest vector. Negative if closer to first vector, positive if closer to the second vector.
        @return true if projected point is inside the area, else false
*/
bool IsPointWithinSectorBetweenTwoLines(SE_Vector p, SE_Vector l0p0, SE_Vector l0p1, SE_Vector l1p0, SE_Vector l1p1, double& sNorm);

/**
        Check whether projected point is in between vector endpoints, or outside
        NOTE: Assumes the x3, y3 point to be ON the line (x1,y1 - x2,y2)
        @param x3 X-coordinate of the point to check
        @param y3 Y-coordinate of the point to check
        @param x1 X-coordinate of the first endpoint of the line
        @param y1 Y-coordinate of the first endpoint of the line
        @param x2 X-coordinate of the second endpoint of the line
        @param y2 Y-coordinate of the second endpoint of the line
        @param sNorm Reference parameter will contain normalized s value (0:1) in case of point inside line
        else the distance to point projected on extended line behind (negative) or in front (positive)
        @return true if projected point is inside line segment, else false
*/
bool PointInBetweenVectorEndpoints(double x3, double y3, double x1, double y1, double x2, double y2, double& sNorm);

/**
        Measure distance from point to edge. Strategy: Project the point on the edge interior or closest endpoint
        @param x3 X-coordinate of the point to check
        @param y3 Y-coordinate of the point to check
        @param x1 X-coordinate of the first endpoint of the edge
        @param y1 Y-coordinate of the first endpoint of the edge
        @param x2 X-coordinate of the second endpoint of the edge
        @param y2 Y-coordinate of the second endpoint of the edge
        @param x Return the X-coordinate of closest point on edge (set = 0 to skip)
        @param y Return the Y-coordinate of closest point on edge (set = 0 to skip)
        @return the distance
*/
double DistanceFromPointToEdge2D(double x3, double y3, double x1, double y1, double x2, double y2, double* x, double* y);

/**
        Measure distance from point to line given by two points.
        Strategy: Find and measure distance to closest/perpendicular point on line
        @param x3 X-coordinate of the point to check
        @param y3 Y-coordinate of the point to check
        @param x1 X-coordinate of the first point on line
        @param y1 Y-coordinate of the first point on line
        @param x2 X-coordinate of the second first point on line
        @param y2 Y-coordinate of the second first point on line
        @param x Return the X-coordinate of closest point on line
        @param y Return the Y-coordinate of closest point on line
        @return the distance
*/
double DistanceFromPointToLine2D(double x3, double y3, double x1, double y1, double x2, double y2, double* x, double* y);

/**
        Measure signed distance from point to line given by point and angle.
        Strategy: Find and measure distance to closest/perpendicular point on line
        @param x3 X-coordinate of the point to check
        @param y3 Y-coordinate of the point to check
        @param x1 X-coordinate of a point on the line
        @param y1 Y-coordinate of a point on the line
        @param angle angle of the line
        @return the distance, positive if on right side, negative on left
*/
double DistanceFromPointToLine2DWithAngle(double x3, double y3, double x1, double y1, double angle);

/**
        Find out whether the point is left or right to a vector
*/
int PointSideOfVec(double px, double py, double vx1, double vy1, double vx2, double vy2);

/**
        Retrieve the length of a 2D line segment
*/
double GetLengthOfLine2D(double x1, double y1, double x2, double y2);

/**
        Retrieve the length of a 2D vector
*/
double GetLengthOfVector2D(double x, double y);

/**
        Retrieve the length of a 3D vector
*/
double GetLengthOfVector3D(double x, double y, double z);

/**
        Rotate a 2D vector
*/
void RotateVec2D(double x, double y, double angle, double& xr, double& yr);

/**
        Convert target (x,y) coordinates to coordinate system of the host
*/
void Global2LocalCoordinates(double  xTargetGlobal,
                             double  yTargetGlobal,
                             double  xHostGlobal,
                             double  yHostGlobal,
                             double  angleHost,
                             double& targetXforHost,
                             double& targetYforHost);

/**
        Convert target (x,y) coordinates to the global coordinate system
*/
void Local2GlobalCoordinates(double& xTargetGlobal,
                             double& yTargetGlobal,
                             double  xHostGlobal,
                             double  yHostGlobal,
                             double  thetaGlobal,
                             double  targetXforHost,
                             double  targetYforHost);

double GetAngleBetweenVectors3D(double x1, double y1, double z1, double x2, double y2, double z2);

/**
        Normalize a 2D vector
*/
void NormalizeVec2D(double x, double y, double& xn, double& yn);

/**
        Normalize a 3D vector
*/
void NormalizeVec3D(double x, double y, double z, double& xn, double& yn, double& zn);

/**
        Find parallel line at specified offset (- means left, + right)
*/
void OffsetVec2D(double x0, double y0, double x1, double y1, double offset, double& xo0, double& yo0, double& xo1, double& yo1);

/**
        Get Euler angles in local coordinates after rotation Z0 * Y * Z1 (heading, pitch, heading)
*/
void ZYZ2EulerAngles(double z0, double y, double z1, double& h, double& p, double& r);

/**
        Get Euler angles in local coordinates after rotation Z0 * Y * Z1 (heading, pitch, heading)
*/
void R0R12EulerAngles(double h0, double p0, double r0, double h1, double p1, double r1, double& h, double& p, double& r, double (&m)[3][3]);

void RotateY(double y_value, double roll, double pitch, double yaw, double v[3]);

void CreateRotationMatrix3d(double roll, double pitch, double yaw, double R[3][3]);

int InvertMatrix3(const double m[3][3], double mi[3][3]);

/**
        Get Euler angles for the orientation relative road surface orientation
        Rotation_rel = Rotation_road_inverse * Rotation_abs
*/
void CalcRelAnglesFromRoadAndAbsAngles(double  h_road,
                                       double  p_road,
                                       double  r_road,
                                       double  h_abs,
                                       double  p_abs,
                                       double  r_abs,
                                       double& h_rel,
                                       double& p_rel,
                                       double& r_rel);

void MultMatrixVector3d(const double m[3][3], const double v0[3], double v1[3]);
void MultMatrixMatrix3d(const double m0[3][3], const double m1[3][3], double m_out[3][3]);

void RotateVec3d(const double h0,
                 const double p0,
                 const double r0,
                 const double x0,
                 const double y0,
                 const double z0,
                 double&      x1,
                 double&      y1,
                 double&      z1);

void InverseRotateVec3d(double h, double p, double r, double x, double y, double z, double& x_out, double& y_out, double& z_out);

/**
        Change byte order - can be useful for IP communication with non Intel platforms
*/
void SwapByteOrder(unsigned char* buf, int data_type_size, int buf_size);

bool IsNumber(const std::string& str, int max_digits = -1);

/**
 * Given an input baseRgb, get the scaled minimum and maximum values for each channel
 * Useful if needing to make a color dark/bright while maintaining color relations
 */
void GetRgbMinMaxColor(const double* baseRgb, double* minRgb, double* maxRgb, size_t RGB_ARRAY_SIZE = 3);

/**
        Check whether array contains at least one non-zero element
*/
bool ArrayZeroToOne(double array[], size_t size);

/**
 * Checks if a string is a valid XML dateTime. A missing timezone is treated as UTC.
 */
bool IsValidDateTimeFormat(const std::string& dateTimeString);

/**
 * Extracts seconds since midnight from a valid XML dateTime in ISO8601, ignoring the timezone.
 */
uint32_t GetSecondsSinceMidnight(const std::string& dateTimeString);

/**
 * Parse an XML dateTime into whole UTC Unix seconds, ignoring fractional seconds.
 * A missing timezone is treated as UTC. Returns false for invalid values.
 */
bool ParseDateTimeToUTC(const std::string& datetime, int64_t& seconds);

/**
 * Compare two XML dateTimes in UTC, including fractional seconds.
 * On success, comparison is negative, zero, or positive when lhs is before, equal to, or after rhs.
 * Returns false if either value is invalid. A missing timezone is treated as UTC.
 */
bool CompareDateTimes(const std::string& lhs, const std::string& rhs, int& comparison);

/**
 * Format whole UTC Unix seconds as an XML dateTime.
 * The fractional seconds and timezone suffix (Z or +hh:mm/-hh:mm) are copied from reference, if it has none the result has none either.
 */
std::string FormatDateTimeFromUTC(int64_t seconds, const std::string& reference);

/**
 * Converts a time in seconds to a sun intensity factor.
 * The sun intensity factor is calculated based on the time of day, where 0 seconds corresponds to midnight (00:00:00)
 * and 86400 seconds corresponds to the end of the day (23:59:59).
 * The function uses a sine function to model the sun's intensity throughout the day.
 *
 * @param seconds The time in seconds since midnight (00:00:00).
 * @return The sun intensity factor, which ranges from 0.0 to 1.0.
 */
double GetSecondsToFactor(int seconds);

#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7)
#else
#include <thread>
#include <mutex>
#endif

class SE_Thread
{
public:
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
    SE_Thread() : thread_()
    {
    }
#else
    SE_Thread()
    {
    }
#endif
    ~SE_Thread();

    void Wait();
    void Start(void (*func_ptr)(void*), void* arg);

private:
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
    void* thread_;
#else
    std::thread thread_;
#endif
};

class SE_Mutex
{
public:
    SE_Mutex();

    void Lock();
    void Unlock();

private:
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
    void* mutex_;
#else
    std::mutex  mutex_;
#endif
};

// Semaphore implementation based on this "thread":
// https://stackoverflow.com/questions/4792449/c0x-has-no-semaphores-how-to-synchronize-threads/4793662#4793662
// But adapted for use cases where a thread should wait until a series, not necessarily overlapping, tasks from
// potentially various threads has been finished, e.g:
// 1. Raise flag from main thread when main application thread initiates rendering of scenario image
// 2. Lower flag from render thread when image has been created and copied into RAM
// 3. Meanwhile, main thread waits for the flag to fall and then can fetch the image
//
class SE_Semaphore
{
public:
    SE_Semaphore() : flag(0)
    {
    }

    inline void Set()
    {
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7)
#elif (defined __MINGW32__)
#else
        std::unique_lock<std::mutex> lock(mtx);
#endif
        flag = true;
    }

    inline void Release()
    {
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
        flag = false;
#else
        std::unique_lock<std::mutex> lock(mtx);
        flag = false;
        cv.notify_one();  // notify the waiting thread
#endif
    }

    inline void Wait()
    {
#if !(defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
        std::unique_lock<std::mutex> lock(mtx);
        if (flag == true)
        {
            cv.wait(lock);  // wait on the mutex until notify is called
        }
#endif
    }

private:
#if (defined WINVER && WINVER == _WIN32_WINNT_WIN7 || __MINGW32__)
#else
    std::mutex              mtx;
    std::condition_variable cv;
#endif
    bool flag;
};

// Converts string to bool pair, first is set if value is bool and second is value of conversion
// caller should check first before using second. This function will take:
// true, True, TRUE as true
// false, False, FALSE as false
std::pair<bool, bool> StrToBool(const std::string& val);

// Splits string with delimiter
std::vector<std::string> SplitString(const std::string& str, char delimiter);

// Splits string with delimiter, but ignores delimiter inside quotes
std::vector<std::string> SplitQuotedString(const std::string& str, char delim);
std::string              DirNameOf(const std::string& fname);
std::string              FileNameOf(const std::string& fname);
std::string              LastDirOfFolderPath(const std::string& path);
bool                     IsDirectoryName(const std::string& string);
std::string              FileNameExtOf(const std::string& fname);
std::string              FileNameWithoutExtOf(const std::string& fname);
std::string              FilePathWithoutExtOf(const std::string& fpath);

// Normalize path, similar to fs::lexically_normal()
std::string LexicallyNormalizePath(const std::string& path_str);
std::string ToLower(const std::string in_str);
std::string ToLower(const char* in_str);
FILE*       FileOpen(const char* filename, const char* mode);

int            strtoi(std::string s);
unsigned int   strtoui(std::string s);
unsigned short strtous(std::string s);
double         strtod(std::string s);

/**
        Copy string
        @param dest Destination buffer (resulting copy)
        @param src Source buffer (original string)
        @param size Maximum character written, including optional added terminating null (see terminate parameter)
        @param terminate If true the dest will always be terminated, at latest at dest[size-1]
*/
void        StrCopy(char* dest, const char* src, size_t size, bool terminate = true);
std::string GetVersionInfoForLog();

// Global Vehicle Data Logger
class CSV_Logger
{
public:
    typedef void (*FuncPtr)(const char*);

    // Instantiator
    static CSV_Logger& Inst();

    // Call this first for each timestep, before LogVehicleData()
    void LogEntryHeader(double timestamp);

    // Logging function called by VehicleLogger object using pass by value
    void LogVehicleData(bool        isendline,
                        char const* name,
                        int         id,
                        double      speed,
                        double      wheel_angle,
                        double      wheel_rot,
                        double      bb_x,
                        double      bb_y,
                        double      bb_z,
                        double      bb_length,
                        double      bb_width,
                        double      bb_height,
                        double      posX,
                        double      posY,
                        double      posZ,
                        double      velX,
                        double      velY,
                        double      velZ,
                        double      accX,
                        double      accY,
                        double      accZ,
                        double      distance_road,   // s (longitudinal distance along current road)
                        double      distance_lanem,  // t (lateral offset from reference lane)
                        int         lane_id,
                        double      lane_offset,  // lateral offset from current lane center
                        double      heading,
                        double      heading_rate,
                        double      heading_angle,
                        double      heading_angle_driving_direction,
                        double      pitch,
                        double      curvature,
                        char const* collisions,
                        ...);

    void SetCallback(FuncPtr callback);
    void Open(std::string scenario_filename, int numvehicles, std::string csv_filename);

private:
    // Constructor to be called by instantiator
    CSV_Logger();

    // Destructor
    ~CSV_Logger();

    // Counter for indexing each log entry
    int data_index_;

    // File output stream
    std::ofstream file_;

    // Callback function pointer for error logging
    FuncPtr callback_;
};

// Argument parser

class SE_Option
{
public:
    std::string              opt_str_;
    std::string              opt_desc_;
    std::string              opt_arg_;
    bool                     set_ = false;
    std::vector<std::string> arg_value_;
    std::string              default_value_;
    bool                     persistent_          = false;
    bool                     autoApply_           = false;
    bool                     isSingleValueOption_ = false;
    bool                     isDefaultArgument_   = false;

    SE_Option()
    {
    }

    SE_Option(std::string opt_str,
              std::string opt_desc,
              std::string opt_arg             = "",
              std::string default_value       = "",
              bool        autoApply           = false,
              bool        isSingleValueOption = false,
              bool        isDefaultArgument   = false)
        : opt_str_(opt_str),
          opt_desc_(opt_desc),
          opt_arg_(opt_arg),
          set_(false),
          default_value_(default_value),
          autoApply_(autoApply),
          isSingleValueOption_(isSingleValueOption),
          isDefaultArgument_(isDefaultArgument)
    {
    }

    void Usage() const;
    bool IsSpecified() const;
    // returns first value, or given index, of the option
    std::string GetValue(int index = 0) const;
};

class SE_Options
{
#define OPT_PREFIX "--"

public:
    SE_Options()
    {
        option_.resize(esmini_options::CONFIG_ENUM::CONFIGS_COUNT);
    }
    void AddOption(std::string opt_str,
                   std::string opt_desc,
                   std::string opt_arg             = "",
                   std::string default_value       = "",
                   bool        autoApply           = false,
                   bool        isSingleValueOption = true,
                   bool        isDefaultArgument   = false);

    void PrintUsage();
    void PrintUnknownArgs(std::string message = "Unrecognized arguments:") const;
    bool GetOptionSet(std::string opt);
    bool GetOptionSetByEnum(esmini_options::CONFIG_ENUM opt);
    bool IsOptionArgumentSet(std::string opt);

    // Get option value by name and index if present otherwise will return empty string
    std::string GetOptionValue(std::string opt, unsigned int index = 0);

    // Get option value by enum and index if present otherwise will return empty string
    std::string GetOptionValueByEnum(esmini_options::CONFIG_ENUM opt);

    // returns all the values set for the option
    std::vector<std::string>& GetOptionValues(std::string opt);
    int                       ParseArgs(int argc, const char* const argv[]);
    // sets default values to options which are auto defaulted and are unset
    void                      ApplyDefaultValues();
    std::vector<std::string>& GetOriginalArgs()
    {
        return originalArgs_;
    }

    bool IsInOriginalArgs(std::string opt);
    bool HasUnknownArgs() const;
    void Reset();
    int  ChangeOptionArg(std::string opt, std::string new_value, int index = 0);
    int  SetOptionValue(std::string opt, std::string value, bool add = false, bool persistent = false);
    // it does the whole cleanup of the option i.e. unsets, non-persists and clears value(s) of the option
    int UnsetOption(const std::string& opt);
    // clears only value(s) of the option and let the other flags as they are
    int         ClearOption(const std::string& opt);
    std::string GetSetOptionsAsStr() const;

    // Get option by name if present otherwise will return null
    SE_Option* GetOption(std::string opt);

    // Get option by name if present otherwise will return null
    SE_Option* GetOptionByEnum(esmini_options::CONFIG_ENUM opt);

    void        SetAppName(std::string app_name);
    std::string GetAppName() const;

private:
    // std::unordered_map<std::string, SE_Option> option_;
    std::vector<SE_Option>   option_;
    std::vector<SE_Option*>  optionOrder_;  // To maintain the order of insertion of options, to print in help
    std::string              app_name_;
    std::vector<std::string> originalArgs_;
    std::vector<std::string> unknown_args_;
    SE_Option*               default_option_ = nullptr;
};

class SE_SystemTime
{
public:
    __int64 start_time_;

    SE_SystemTime() : start_time_(SE_getSystemTimeMilliseconds())
    {
    }
    void Reset()
    {
        start_time_ = SE_getSystemTimeMilliseconds();
    }
    double GetS() const
    {
        return 1E-3 * static_cast<double>(SE_getSystemTimeMilliseconds() - start_time_);
    }
};

class SE_SystemTimer
{
public:
    __int64 start_time_;
    double  duration_;

    SE_SystemTimer() : start_time_(0), duration_(0)
    {
    }
    void Start()
    {
        start_time_ = SE_getSystemTimeMilliseconds();
    }
    void Start(double duration)
    {
        start_time_ = SE_getSystemTimeMilliseconds();
        duration_   = duration;
    }

    void Reset()
    {
        start_time_ = 0;
    }
    bool Started() const
    {
        return start_time_ > 0 ? true : false;
    }
    void SetDuration(double duration)
    {
        duration_ = duration;
    }
    double Elapsed() const
    {
        return 1E-3 * static_cast<double>(SE_getSystemTimeMilliseconds() - start_time_);
    }
    double Remaining() const
    {
        if (Expired())
        {
            return 0;
        }
        else
        {
            return duration_ - Elapsed();
        }
    }
    bool Expired() const
    {
        return Elapsed() > duration_ - SMALL_NUMBER;
    }
};

class SE_SimulationTimer
{
public:
    double start_time_;
    double duration_;

    SE_SimulationTimer() : start_time_(0), duration_(0)
    {
    }
    void Start(double timestamp_s, double duration)
    {
        start_time_ = timestamp_s;
        duration_   = duration;
    }

    void Reset()
    {
        start_time_ = 0;
        duration_   = 0;
    }

    double Remaining(double timestamp_s) const
    {
        if (Expired(timestamp_s))
        {
            return 0;
        }
        else
        {
            return duration_ - Elapsed(timestamp_s);
        }
    }

    bool Started()
    {
        return duration_ > SMALL_NUMBER;
    }
    double Elapsed(double timestamp_s) const
    {
        return timestamp_s - start_time_;
    }
    bool Expired(double timestamp_s) const
    {
        return timestamp_s - start_time_ > duration_ - SMALL_NUMBER;
    }
    double GetDuration() const
    {
        return duration_;
    }
};

class DampedSpring
{
    /*
        https://en.wikipedia.org/wiki/Mass-spring-damper_model
    */
public:
    // Custom damping factor, set 0 for no damping
    DampedSpring() : x_(0), x0_(0), t_(0), t_sqrt_(0), d_(0), v_(0), a_(0), critical_(false){};

    // Custom damping factor, set 0 for no damping
    DampedSpring(double startValue, double targetValue, double tension, double damping)
        : x_(startValue),
          x0_(targetValue),
          t_(tension),
          t_sqrt_(sqrt(tension)),
          d_(damping),
          v_(0),
          a_(0),
          critical_(false){};

    // Critically damped (optimal)
    DampedSpring(double startValue, double targetValue, double tension)
        : x_(startValue),
          x0_(targetValue),
          t_(tension),
          t_sqrt_(sqrt(tension)),
          d_(2 * t_sqrt_),
          v_(0),
          a_(0),
          critical_(true){};

    void Update(double timeStep)
    {
        a_ = -t_ * (x_ - x0_) - d_ * v_;
        v_ = v_ + a_ * timeStep;
        x_ = x_ + v_ * timeStep;
    }

    void UpdateCriticalClosedForm(double timeStep)
    {
        if (!critical_ || timeStep < 0.0)
        {
            Update(timeStep);
            return;
        }

        double w     = t_sqrt_;
        double e     = x_ - x0_;
        double c     = v_ + w * e;
        double decay = exp(-w * timeStep);
        x_           = x0_ + (e + c * timeStep) * decay;
        v_           = (v_ - w * c * timeStep) * decay;
        a_           = -t_ * (x_ - x0_) - 2 * w * v_;
    }

    void SetValue(double value)
    {
        x_ = value;
    }
    double GetValue() const
    {
        return x_;
    }
    double GetV() const
    {
        return v_;
    }
    double GetA() const
    {
        return a_;
    }
    void SetV(double value)
    {
        v_ = value;
    }
    void SetTargetValue(double targetValue)
    {
        x0_ = targetValue;
    }
    double GetTargetValue() const
    {
        return x0_;
    }

    void SetTension(double tension)
    {
        t_      = tension;
        t_sqrt_ = sqrt(t_);
        if (critical_)
        {
            d_ = 2 * t_sqrt_;
        }
    }

    double GetTension() const
    {
        return t_;
    }

    void SetDamping(double damping)
    {
        d_        = damping;
        critical_ = false;
    }

    void SetOptimalDamping()
    {
        d_        = 2 * t_sqrt_;
        critical_ = true;
    }

private:
    double x_;
    double x0_;
    double t_;
    double t_sqrt_;
    double d_;
    double v_;
    double a_;
    bool   critical_;
};

class SE_Rand
{
public:
    struct DistributionRange
    {
        bool   is_set      = false;
        double lower_limit = 0.0;
        double upper_limit = 0.0;
    };

    struct HistogramBin
    {
        DistributionRange range;
        double            weight = 0.0;
    };

    SE_Rand()
    {
        ResetSeed();
    }

    void ResetSeed()
    {
        seed_ = std::random_device{}();
        gen_.seed(seed_);
    }

    void SetSeed(unsigned int seed)
    {
        seed_ = seed;
        gen_.seed(seed_);
    }

    // Preserve independent, reproducible streams for each run of a parameter set.
    void SetSeedForRun(unsigned int seed, unsigned int index, unsigned int attempt = 0)
    {
        std::seed_seq seq{seed, attempt, index};
        uint32_t      run_seed;
        seq.generate(&run_seed, &run_seed + 1);
        SetSeed(run_seed);
    }

    // Get an integer in the range (min, max) NOTE: including max

    // cppcheck-suppress functionConst
    // This function is intentionally not marked as const because it calls gen_ (std::mt19937), which modifies internal state each time a number is
    // generated. Although no visible state is changed, the Random Number Generator state must be advanced, so the function is not logically const.
    // Get an integer in the range (min, max) NOTE: including max
    int GetNumberBetween(int min, int max)
    {
        if (max < min)
        {
            return min;
        }

        return std::uniform_int_distribution<>{min, max}(gen_);
    }
    // cppcheck-suppress functionConst
    // This function is intentionally not marked as const because it calls gen_ (std::mt19937), which modifies internal state each time a number is
    // generated. Although no visible state is changed, the Random Number Generator state must be advanced, so the function is not logically const.
    double GetReal()  // returns a floating point number between 0 and 1
    {
        return std::uniform_real_distribution<>{}(gen_);
    }
    // cppcheck-suppress functionConst
    // This function is intentionally not marked as const because it calls gen_ (std::mt19937), which modifies internal state each time a number is
    // generated. Although no visible state is changed, the Random Number Generator state must be advanced, so the function is not logically const.
    double GetRealBetween(double min, double max)
    {
        return std::uniform_real_distribution<>{min, max}(gen_);
    }

    // cppcheck-suppress functionConst
    // This function is intentionally not marked as const because it calls gen_ (std::mt19937), which modifies internal state each time a number is
    // generated. Although no visible state is changed, the Random Number Generator state must be advanced, so the function is not logically const.
    size_t GetWeightedIndex(const std::vector<double>& weights)
    {
        return std::discrete_distribution<size_t>{weights.begin(), weights.end()}(gen_);
    }

    double GetNormal(double                   expected_value,
                     double                   variance,
                     const DistributionRange& range,
                     bool&                    clamped,
                     unsigned int             max_resamples = DEFAULT_RESAMPLING_COUNT)
    {
        clamped = false;
        if (variance < SMALL_NUMBER)
        {
            return expected_value;
        }
        std::normal_distribution<double> distribution(expected_value, sqrt(variance));
        return SampleTruncated([&]() { return distribution(gen_); }, range, clamped, max_resamples);
    }

    // Mean and variance describe the log-normal itself, not the underlying normal.
    double GetLogNormal(double                   expected_value,
                        double                   variance,
                        const DistributionRange& range,
                        bool&                    clamped,
                        unsigned int             max_resamples = DEFAULT_RESAMPLING_COUNT)
    {
        clamped = false;
        if (variance < SMALL_NUMBER)
        {
            return expected_value;
        }
        double                              sigma2 = log1p(variance / (expected_value * expected_value));
        double                              mu     = log(expected_value) - 0.5 * sigma2;
        std::lognormal_distribution<double> distribution(mu, sqrt(sigma2));
        return SampleTruncated([&]() { return distribution(gen_); }, range, clamped, max_resamples);
    }

    int GetPoisson(double expected_value, const DistributionRange& range, bool& clamped, unsigned int max_resamples = DEFAULT_RESAMPLING_COUNT)
    {
        std::poisson_distribution<int> distribution(expected_value);
        return static_cast<int>(SampleTruncated([&]() { return static_cast<double>(distribution(gen_)); }, range, clamped, max_resamples));
    }

    double GetHistogram(const std::vector<HistogramBin>& bins)
    {
        std::vector<double> weights(bins.size());
        std::transform(bins.begin(), bins.end(), weights.begin(), [](const HistogramBin& bin) { return bin.weight; });
        const HistogramBin& bin = bins[GetWeightedIndex(weights)];
        return GetRealBetween(bin.range.lower_limit, bin.range.upper_limit);
    }

    unsigned int GetSeed() const
    {
        return seed_;
    }
    std::mt19937& GetGenerator()
    {
        return gen_;
    }

private:
    // Rejection sampling preserves the truncated shape; report the clamp fallback to the caller.
    template <typename Draw>
    double SampleTruncated(Draw draw, const DistributionRange& range, bool& clamped, unsigned int max_resamples)
    {
        clamped      = false;
        double value = draw();
        for (unsigned int i = 0; range.is_set && (value < range.lower_limit || value > range.upper_limit); i++)
        {
            if (i >= max_resamples)
            {
                clamped = true;
                return CLAMP(value, range.lower_limit, range.upper_limit);
            }
            value = draw();
        }
        return value;
    }

    unsigned int seed_;
    std::mt19937 gen_;
};

class DirtyBits
{
public:
    bool Check(uint64_t bits) const
    {
        return bool(bits_[readLayer] & bits);
    }

    void Set(uint64_t bitmask)
    {
        bits_[0] = bitmask;
    }

    void SetBits(uint64_t bits)
    {
        bits_[0] |= bits;
    }

    uint64_t Get() const
    {
        return bits_[readLayer];
    }

    void ClearBits(uint64_t bits)
    {
        bits_[0] &= ~bits;
    }

    void Clear()
    {
        bits_[0] = 0;
    }

    void SwapAndClear()
    {
        bits_[1] = bits_[0];
        bits_[0] = 0;
    }

    static void SetReadFront()
    {
        readLayer = 0;
    }

    static void SetReadBack()
    {
        readLayer = 1;
    }

private:
    uint64_t              bits_[2]  = {0, 0};  // two layers; 0/FRONT (current step) and BACK/0 (previous step)
    static inline uint8_t readLayer = 0;       // 0 = FRONT, 1 = BACK (write index is always FRONT)
};

class SE_Env
{
public:
    SE_Env()
        : osiMaxLongitudinalDistance_(OSI_MAX_LONGITUDINAL_DISTANCE),
          osiMaxLateralDeviation_(OSI_MAX_LATERAL_DEVIATION),
          datFilePath_(""),
          exeFilePath_(""),
          oscFilePath_(""),
          collisionDetection_(false),
          saveImagesToRAM_(false),
          ghost_mode_(GhostMode::NORMAL),
          ghost_headstart_(0.0),
          osiTimeStamp_(OSI_TIMESTAMP_UNDEFINED)
    {
    }

    static SE_Env& Inst();

    std::string CreateISOTimestamp();

    void SetOSITimeStamp(unsigned long long timestamp)
    {
        osiTimeStamp_ = timestamp;
    }
    unsigned long long GetOSITimeStamp() const
    {
        return osiTimeStamp_;
    }
    bool IsOSITimeStampSet() const
    {
        return osiTimeStamp_ != OSI_TIMESTAMP_UNDEFINED;
    }
    void ResetOSITimeStamp()
    {
        osiTimeStamp_ = OSI_TIMESTAMP_UNDEFINED;
    }
    void SetOSIMaxLongitudinalDistance(double maxLongitudinalDistance)
    {
        osiMaxLongitudinalDistance_ = maxLongitudinalDistance;
    }
    void SetOSIMaxLateralDeviation(double maxLateralDeviation)
    {
        osiMaxLateralDeviation_ = maxLateralDeviation;
    }
    double GetOSIMaxLongitudinalDistance() const
    {
        return osiMaxLongitudinalDistance_;
    }
    double GetOSIMaxLateralDeviation() const
    {
        return osiMaxLateralDeviation_;
    }
    void SetCollisionDetection(bool enable)
    {
        collisionDetection_ = enable;
    }
    bool GetCollisionDetection() const
    {
        return collisionDetection_;
    }
    std::vector<std::string>& GetPaths()
    {
        return SE_Env::Inst().GetOptions().GetOptionValues("path");
    }
    int  AddPath(std::string path);
    void ClearPaths()
    {
        SE_Env::Inst().GetOptions().ClearOption("path");
    }
    double GetSystemTime() const
    {
        return systemTime_.GetS();
    }

    void SetDatFilePath(std::string datFilePath)
    {
        datFilePath_ = datFilePath;
    }

    std::string GetDatFilePath() const
    {
        return datFilePath_;
    }

    void SetOSCFilePath(std::string oscFilePath)
    {
        oscFilePath_ = oscFilePath;
    }

    std::string GetOSCFilePath() const
    {
        return oscFilePath_;
    }

    std::string GetEXEFilePath()
    {
        if (exeFilePath_.empty())
        {
            exeFilePath_ = GetDefaultPath();
        }

        return exeFilePath_;
    }

    /**
        Set flag controlling whether rendered images are saved and hence can be fetched
        @param state true/false
    */
    void SaveImagesToRAM(bool state)
    {
        saveImagesToRAM_ = state;
    }

    bool GetSaveImagesToRAM() const
    {
        return saveImagesToRAM_;
    }

    std::string GetModelFilenameById(int model_id);
    void        ClearModelFilenames()
    {
        entity_model_map_.clear();
    }

    SE_Rand& GetRand()
    {
        return rand_;
    }

    GhostMode GetGhostMode() const
    {
        return ghost_mode_;
    }

    void SetGhostMode(GhostMode mode)
    {
        ghost_mode_ = mode;
    }

    double GetGhostHeadstart(void) const
    {
        return ghost_headstart_;
    }

    void SetGhostHeadstart(double headstart_time)
    {
        ghost_headstart_ = headstart_time;
    }

    SE_Options& GetOptions()
    {
        return opt;
    };

private:
    double                     osiMaxLongitudinalDistance_;
    double                     osiMaxLateralDeviation_;
    std::string                datFilePath_;
    std::string                exeFilePath_;  // path to executable or library
    std::string                oscFilePath_;  // resolved osc file path
    SE_SystemTime              systemTime_;
    SE_Rand                    rand_;
    bool                       collisionDetection_;
    bool                       saveImagesToRAM_;
    std::map<int, std::string> entity_model_map_;
    GhostMode                  ghost_mode_;
    double                     ghost_headstart_;
    SE_Options                 opt;
    unsigned long long         osiTimeStamp_;
};

/**
        Store RGB (3*8 bits color values) image data as a PPM image file
        PPM info: http://paulbourke.net/dataformats/ppm/
        @param filename File name including extension which should be ".ppm", e.g. "img0.ppm"
        @param width Width
        @param height Height
        @param rgbData Array of color values
        @param pixelSize 3 for RGB/BGR
        @param pixelFormat 0=Unspecified, 0x1907=RGB (GL_RGB), 0x80E0=BGR (GL_BGR)
        @param upsidedown false=lines stored from top to bottom, true=lines stored from bottom to top
        @return 0 if OK, -1 if failed to open file, -2 if unexpected pixelSize
*/
int SE_WritePPM(const char* filename, int width, int height, const unsigned char* data, int pixelSize, int pixelFormat, bool upsidedown);

/**
        Store RGB or BGR (3*8 bits color values) image data as a TGA image file
        TGA spec: https://www.dca.fee.unicamp.br/~martino/disciplinas/ea978/tgaffs.pdf
        TGA brief: http://paulbourke.net/dataformats/tga/
        @param filename File name including extension which should be ".tga", e.g. "img0.tga"
        @param width Width
        @param height Height
        @param rgbData Array of color values
        @param pixelSize 3 (RGB) or 4 (RGBA)
        @param pixelFormat 0=Unspecified, 0x1907=RGB (GL_RGB), 0x80E0=BGR (GL_BGR)
        @param upsidedown false=lines stored from top to bottom, true=lines stored from bottom to top
        @return 0 if OK, -1 if failed to open file, -2 if unexpected pixelSize
*/
int SE_WriteTGA(const char* filename, int width, int height, const unsigned char* data, int pixelSize, int pixelFormat, bool upsidedown);

/**
        Read a CSV file (comma separated values)
        @param filename File name including extension
        @param content Reference to variable where to put the entries (vector of vector of entries - per line)
        @param skip_lines Number of initial lines to skip (e.g. header). Optional (default = 0)
        @return 0 if OK, -1 if failed to open file
*/
int SE_ReadCSVFile(const char* filename, std::vector<std::vector<std::string>>& content, int skip_lines = 0);
