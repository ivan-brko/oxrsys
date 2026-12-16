// SPDX-License-Identifier: MPL-2.0
// Replaces the poses of a headset that lies still by the path of lab_motion.h, at both ends: in what is sent to the Mac
// and in what is given to the compositor. Design: VRL-4, section 5. Only compiled with OXRSYS_LAB_MOTION.

#pragma once

#include "LabOrder.h"

#include <Protocol.h>
#include <lab/lab_motion.h>

namespace lab
{

BuiltInPath PlayablePath();
// False if this device computes another path than the Mac. Takes a few milliseconds.
bool PathIsExact();

// The poses of one refresh. Everything is in the app's room space and for the predicted display time of this refresh.
class Injector
{
public:
    // After xrLocateViews. In: the real eyes and whether they are valid. Out: the same eyes on the path's head.
    // Without valid eyes the last valid ones count.
    void OnRefresh(const standard_v1::State& path, bool valid, Pose eyes[2]);

    // Head and controllers of the path with their speeds, nothing pressed, no tracked hands.
    void Replace(oxr::protocol::TrackingPacket* packet) const;

    // For a pose that the picture was drawn with, the head's or an eye's: what the compositor gets in this refresh.
    Pose Submitted(const Pose& drawn) const { return SubmittedPose(realHead_, path_.head.pose, drawn); }
    const Pose& PathHead() const { return path_.head.pose; }

private:
    standard_v1::State path_;
    Pose realEyes_[2];
    Pose realHead_;
};

} // namespace lab
