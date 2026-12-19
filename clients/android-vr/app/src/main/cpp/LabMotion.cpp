// SPDX-License-Identifier: MPL-2.0

#include "LabMotion.h"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace lab
{

namespace protocol = oxr::protocol;

namespace
{

void ToFloats(const Vec3& from, float (&to)[3])
{
    to[0] = static_cast<float>(from.x);
    to[1] = static_cast<float>(from.y);
    to[2] = static_cast<float>(from.z);
}

bool IsPose(const Pose& pose)
{
    const Quat& q = pose.q;
    const double length = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    return length > 0.5 && length < 2.0 && std::isfinite(pose.p.x + pose.p.y + pose.p.z);
}

} // namespace

BuiltInPath PlayablePath() { return {standard_v1::kName, standard_v1::kSha256}; }

bool PathIsExact() { return standard_v1::Digest() == standard_v1::kDigest; }

void Injector::OnRefresh(const standard_v1::State& path, bool valid, Pose eyes[2])
{
    path_ = path;
    if (valid && IsPose(eyes[0]) && IsPose(eyes[1]))
    {
        std::copy(eyes, eyes + 2, realEyes_);
        // The head as the app defines it: in the middle between the eyes, turned like the left eye.
        realHead_ = {Scale(Add(eyes[0].p, eyes[1].p), 0.5), Normalize(eyes[0].q)};
    }
    for (int eye = 0; eye < 2; ++eye)
    {
        eyes[eye] = InjectedEye(path_.head.pose, realHead_, realEyes_[eye]);
    }
}

void Injector::Replace(oxr::protocol::TrackingPacket* packet) const
{
    const Motion leftAim = Attach(path_.leftHand, standard_v1::kAimOnGrip);
    const Motion rightAim = Attach(path_.rightHand, standard_v1::kAimOnGrip);

    // What says something about the room stays, everything else is the path's.
    constexpr uint32_t kMoving =
        protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE | protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE |
        protocol::TRACKING_FLAG_HEAD_LINEAR_VELOCITY_VALID | protocol::TRACKING_FLAG_HEAD_ANGULAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_LEFT_CONTROLLER_LINEAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_LEFT_CONTROLLER_ANGULAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_RIGHT_CONTROLLER_LINEAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ANGULAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_LEFT_CONTROLLER_AIM_LINEAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_LEFT_CONTROLLER_AIM_ANGULAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_RIGHT_CONTROLLER_AIM_LINEAR_VELOCITY_VALID |
        protocol::TRACKING_FLAG_RIGHT_CONTROLLER_AIM_ANGULAR_VELOCITY_VALID;
    packet->trackingFlags = (packet->trackingFlags & protocol::TRACKING_FLAG_STAGE_BOUNDS_VALID) | kMoving;

    ToFloats(path_.head.pose, packet->headPosition, packet->headOrientation);
    ToFloats(path_.head.linear, packet->headLinearVelocity);
    ToFloats(path_.head.angular, packet->headAngularVelocity);

    ToFloats(path_.leftHand.pose, packet->leftControllerPos, packet->leftControllerRot);
    ToFloats(path_.leftHand.linear, packet->leftControllerLinearVelocity);
    ToFloats(path_.leftHand.angular, packet->leftControllerAngularVelocity);
    ToFloats(leftAim.pose, packet->leftControllerAimPos, packet->leftControllerAimRot);
    ToFloats(leftAim.linear, packet->leftControllerAimLinearVelocity);
    ToFloats(leftAim.angular, packet->leftControllerAimAngularVelocity);

    ToFloats(path_.rightHand.pose, packet->rightControllerPos, packet->rightControllerRot);
    ToFloats(path_.rightHand.linear, packet->rightControllerLinearVelocity);
    ToFloats(path_.rightHand.angular, packet->rightControllerAngularVelocity);
    ToFloats(rightAim.pose, packet->rightControllerAimPos, packet->rightControllerAimRot);
    ToFloats(rightAim.linear, packet->rightControllerAimLinearVelocity);
    ToFloats(rightAim.angular, packet->rightControllerAimAngularVelocity);

    packet->buttonState = 0;
    packet->leftTrigger = packet->rightTrigger = packet->leftGrip = packet->rightGrip = 0.0f;
    std::fill(std::begin(packet->leftThumbstick), std::end(packet->leftThumbstick), 0.0f);
    std::fill(std::begin(packet->rightThumbstick), std::end(packet->rightThumbstick), 0.0f);
    std::fill_n(&packet->leftHandJoints[0][0], sizeof(packet->leftHandJoints) / sizeof(float), 0.0f);
    std::fill_n(&packet->rightHandJoints[0][0], sizeof(packet->rightHandJoints) / sizeof(float), 0.0f);
}

} // namespace lab
