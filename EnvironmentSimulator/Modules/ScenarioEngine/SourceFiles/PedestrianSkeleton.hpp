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

#include <array>

/*
 * Skeleton pose of a walking pedestrian, for output via ASAM OSI 3.8 PedestrianAttributes.
 *
 * The pose comes from a walk cycle extracted from an ASAM OpenMATERIAL 3D human asset (see
 * PedestrianWalkClip.hpp). It is scaled uniformly to the height
 * of the pedestrian. Bone frames follow OpenMATERIAL 3D (x-axis forward, y-axis along the bone,
 * z-axis lateral), and all values are given in the root frame: x forward, y left, z up, origin at the
 * ground projection of the bounding box center.
 *
 * The bone lengths of the actual 3D model are not known. Receivers should apply the bone orientations
 * to the bone lengths of their own model, the positions and lengths are only approximate.
 */
namespace scenarioengine::pedestrian_skeleton
{
    // Number of bones, equal to the number of osi3::MovingObject_PedestrianAttributes_Bone_Type values
    constexpr int kNumBones = 20;

    // Below this speed the pedestrian blends from walking to the standing pose, in m/s
    constexpr double kStandBlendSpeed = 0.3;

    struct BonePose
    {
        double position[3]         = {0.0, 0.0, 0.0};  // joint position in the root frame, m
        double orientation[3]      = {0.0, 0.0, 0.0};  // yaw, pitch, roll of the bone frame in the root frame, rad
        double velocity[3]         = {0.0, 0.0, 0.0};  // joint velocity relative to the root, in the root frame, m/s
        double orientation_rate[3] = {0.0, 0.0, 0.0};  // yaw, pitch, roll rate, rad/s
        double angular_velocity[3] = {0.0, 0.0, 0.0};  // angular velocity relative to the root, in the root frame, rad/s
        double length              = 0.0;              // bone length, m
    };

    using SkeletonPose = std::array<BonePose, kNumBones>;

    // Walking speed the baked cycle is made for, in m/s, for a pedestrian of the given height in m
    double ReferenceSpeed(double height);

    // Distance covered during one full gait cycle (two steps), in m, for a pedestrian of the given height in m
    double StrideLength(double height);

    // Gait cycles per second so that the feet do not slide, for the given signed speed (m/s) and height (m)
    double PhaseRate(double speed, double height);

    // Blend weight between the standing pose (0) and the walk cycle (1) for the given speed in m/s
    double WalkWeight(double speed);

    // Returns the given phase wrapped into [0, 1)
    double WrapPhase(double phase);

    /*
     * Evaluate the skeleton pose.
     * @param phase Gait phase in cycles, wrapped into [0, 1)
     * @param phase_rate Gait cycles per second, used for the bone velocities
     * @param walk_weight Blend between the standing pose (0) and the walk cycle (1)
     * @param height Height of the pedestrian in m, the skeleton is scaled uniformly to it
     * @param pose Resulting bone poses, indexed by OSI bone type
     */
    void Evaluate(double phase, double phase_rate, double walk_weight, double height, SkeletonPose& pose);

    /*
     * Yaw, pitch, roll rates (z-y'-x'' Euler angles as used by OSI) that correspond to the given angular velocity.
     * At pitch = +-90 deg (gimbal lock) the rates are not defined. Then the rotation about the vertical axis is reported as
     * yaw rate and the roll rate is zero. Close to it the rates become large, which is inherent to Euler angle rates.
     */
    void AngularVelocityToEulerRates(const double (&ypr)[3], const double (&w)[3], double (&ypr_rate)[3]);

}  // namespace scenarioengine::pedestrian_skeleton
