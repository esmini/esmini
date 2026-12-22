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

#include "PedestrianSkeleton.hpp"
#include "PedestrianWalkClip.hpp"

#include <algorithm>
#include <cmath>

namespace scenarioengine::pedestrian_skeleton
{
    namespace
    {
        namespace clip = pedestrian_walk_clip;

        static_assert(clip::kNumBones == kNumBones, "The baked walk clip must contain all OSI bone types");

        // Phase step for the central differences of the bone velocities, in cycles
        constexpr double kPhaseStep = 1e-3;

        // Below this |cos(pitch)| the Euler rates are treated as singular
        constexpr double kGimbalLockLimit = 1e-6;

        struct Quat
        {
            double x;
            double y;
            double z;
            double w;
        };

        Quat ToQuat(const double (&q)[4])
        {
            return {q[0], q[1], q[2], q[3]};
        }

        Quat Multiply(const Quat& a, const Quat& b)
        {
            return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
        }

        Quat Conjugate(const Quat& q)
        {
            return {-q.x, -q.y, -q.z, q.w};
        }

        Quat Normalize(const Quat& q)
        {
            const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return {q.x / n, q.y / n, q.z / n, q.w / n};
        }

        Quat Slerp(const Quat& a, const Quat& b_in, double t)
        {
            Quat   b = b_in;
            double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
            if (d < 0.0)
            {
                b = {-b.x, -b.y, -b.z, -b.w};
                d = -d;
            }
            if (d > 0.9995)
            {
                return Normalize({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z), a.w + t * (b.w - a.w)});
            }
            const double theta = std::acos(d);
            const double sa    = std::sin((1.0 - t) * theta) / std::sin(theta);
            const double sb    = std::sin(t * theta) / std::sin(theta);
            return {sa * a.x + sb * b.x, sa * a.y + sb * b.y, sa * a.z + sb * b.z, sa * a.w + sb * b.w};
        }

        void Rotate(const Quat& q, const double (&v)[3], double (&out)[3])
        {
            // v' = v + 2 * r x (r x v + w * v), with r the vector part of q
            const double cx = q.y * v[2] - q.z * v[1] + q.w * v[0];
            const double cy = q.z * v[0] - q.x * v[2] + q.w * v[1];
            const double cz = q.x * v[1] - q.y * v[0] + q.w * v[2];
            out[0]          = v[0] + 2.0 * (q.y * cz - q.z * cy);
            out[1]          = v[1] + 2.0 * (q.z * cx - q.x * cz);
            out[2]          = v[2] + 2.0 * (q.x * cy - q.y * cx);
        }

        // z-y'-x'' Euler angles (yaw, pitch, roll) of a rotation, as used by OSI Orientation3d
        void ToYawPitchRoll(const Quat& q, double (&ypr)[3])
        {
            const double r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            const double r01 = 2.0 * (q.x * q.y - q.z * q.w);
            const double r10 = 2.0 * (q.x * q.y + q.z * q.w);
            const double r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
            const double r20 = 2.0 * (q.x * q.z - q.y * q.w);
            const double r21 = 2.0 * (q.y * q.z + q.x * q.w);
            const double r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);

            ypr[1] = std::asin(std::clamp(-r20, -1.0, 1.0));
            if (std::fabs(r20) < 1.0 - 1e-12)
            {
                ypr[0] = std::atan2(r10, r00);
                ypr[2] = std::atan2(r21, r22);
            }
            else
            {
                // gimbal lock: only yaw - roll (or yaw + roll) is defined, report it all as roll
                ypr[0] = 0.0;
                ypr[2] = std::atan2(-r20 * r01, r11);
            }
        }

        struct GlobalPose
        {
            Quat   rotation[kNumBones];
            double position[kNumBones][3];
        };

        void ForwardKinematics(double phase, double walk_weight, double scale, GlobalPose& pose)
        {
            const double key_pos = WrapPhase(phase) * clip::kNumKeys;
            const int    k0      = std::min(static_cast<int>(key_pos), clip::kNumKeys - 1);
            const int    k1      = (k0 + 1) % clip::kNumKeys;
            const double u       = key_pos - k0;

            for (int b = 0; b < kNumBones; b++)
            {
                const Quat walk  = Slerp(ToQuat(clip::kWalkRotation[k0][b]), ToQuat(clip::kWalkRotation[k1][b]), u);
                const Quat local = Slerp(ToQuat(clip::kStandRotation[b]), walk, walk_weight);

                double translation[3];
                for (int i = 0; i < 3; i++)
                {
                    if (b == 1)  // the hip translation is animated
                    {
                        const double walk_t = (1.0 - u) * clip::kWalkHipTranslation[k0][i] + u * clip::kWalkHipTranslation[k1][i];
                        translation[i]      = scale * ((1.0 - walk_weight) * clip::kStandHipTranslation[i] + walk_weight * walk_t);
                    }
                    else
                    {
                        translation[i] = scale * clip::kRestTranslation[b][i];
                    }
                }

                const int parent = clip::kParent[b];
                if (parent < 0)
                {
                    pose.rotation[b] = Multiply(ToQuat(clip::kRootRotation), local);
                    std::fill(pose.position[b], pose.position[b] + 3, 0.0);
                }
                else
                {
                    double offset[3];
                    Rotate(pose.rotation[parent], translation, offset);
                    pose.rotation[b] = Normalize(Multiply(pose.rotation[parent], local));
                    for (int i = 0; i < 3; i++)
                    {
                        pose.position[b][i] = pose.position[parent][i] + offset[i];
                    }
                }
            }
        }

        // Angular velocity (root frame) that rotates q_before into q_after within dt
        void AngularVelocity(const Quat& q_before, const Quat& q_after, double dt, double (&w)[3])
        {
            Quat d = Multiply(q_after, Conjugate(q_before));
            if (d.w < 0.0)
            {
                d = {-d.x, -d.y, -d.z, -d.w};
            }
            const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
            if (s < 1e-15 || dt < 1e-15)
            {
                std::fill(w, w + 3, 0.0);
                return;
            }
            const double angle = 2.0 * std::atan2(s, d.w);
            w[0]               = d.x / s * angle / dt;
            w[1]               = d.y / s * angle / dt;
            w[2]               = d.z / s * angle / dt;
        }

        double Scale(double height)
        {
            return height > 0.0 ? height / clip::kReferenceHeight : 1.0;
        }
    }  // namespace

    double ReferenceSpeed(double height)
    {
        return clip::kReferenceSpeed * Scale(height);
    }

    double StrideLength(double height)
    {
        return ReferenceSpeed(height) * clip::kCycleDuration;
    }

    double PhaseRate(double speed, double height)
    {
        return speed / StrideLength(height);
    }

    double WalkWeight(double speed)
    {
        const double x = std::clamp(std::fabs(speed) / kStandBlendSpeed, 0.0, 1.0);
        return x * x * (3.0 - 2.0 * x);
    }

    double WrapPhase(double phase)
    {
        const double wrapped = phase - std::floor(phase);
        return wrapped < 1.0 ? wrapped : 0.0;
    }

    void AngularVelocityToEulerRates(const double (&ypr)[3], const double (&w)[3], double (&ypr_rate)[3])
    {
        // w = yaw_rate * ez + pitch_rate * Rz(yaw) * ey + roll_rate * Rz(yaw) * Ry(pitch) * ex
        const double cy = std::cos(ypr[0]);
        const double sy = std::sin(ypr[0]);
        const double cp = std::cos(ypr[1]);
        const double sp = std::sin(ypr[1]);

        const double horizontal = w[0] * cy + w[1] * sy;  // component along the horizontal projection of the bone x-axis
        ypr_rate[1]             = -w[0] * sy + w[1] * cy;
        if (std::fabs(cp) > kGimbalLockLimit)
        {
            ypr_rate[2] = horizontal / cp;
            ypr_rate[0] = w[2] + ypr_rate[2] * sp;
        }
        else
        {
            ypr_rate[2] = 0.0;
            ypr_rate[0] = w[2];
        }
    }

    void Evaluate(double phase, double phase_rate, double walk_weight, double height, SkeletonPose& pose)
    {
        const double scale  = Scale(height);
        const double weight = std::clamp(walk_weight, 0.0, 1.0);

        GlobalPose now;
        GlobalPose before;
        GlobalPose after;
        ForwardKinematics(phase, weight, scale, now);
        const bool moving = std::fabs(phase_rate) > 0.0 && weight > 0.0;
        if (moving)
        {
            ForwardKinematics(phase - kPhaseStep, weight, scale, before);
            ForwardKinematics(phase + kPhaseStep, weight, scale, after);
        }
        const double dt   = moving ? 2.0 * kPhaseStep / std::fabs(phase_rate) : 0.0;  // time between before and after
        const double sign = phase_rate < 0.0 ? -1.0 : 1.0;

        for (int b = 0; b < kNumBones; b++)
        {
            BonePose& bone = pose[static_cast<size_t>(b)];
            bone           = BonePose();
            bone.length    = scale * clip::kLength[b];
            if (clip::kParent[b] < 0)
            {
                continue;  // the root defines the reference frame: zero position, orientation and motion
            }

            std::copy(now.position[b], now.position[b] + 3, bone.position);
            ToYawPitchRoll(now.rotation[b], bone.orientation);
            if (!moving)
            {
                continue;
            }

            const Quat& q_from = sign > 0.0 ? before.rotation[b] : after.rotation[b];
            const Quat& q_to   = sign > 0.0 ? after.rotation[b] : before.rotation[b];
            AngularVelocity(q_from, q_to, dt, bone.angular_velocity);
            AngularVelocityToEulerRates(bone.orientation, bone.angular_velocity, bone.orientation_rate);
            for (int i = 0; i < 3; i++)
            {
                bone.velocity[i] = (after.position[b][i] - before.position[b][i]) / (2.0 * kPhaseStep) * phase_rate;
            }
        }
    }

}  // namespace scenarioengine::pedestrian_skeleton
