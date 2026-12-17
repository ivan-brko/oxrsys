// SPDX-License-Identifier: MPL-2.0

#pragma once

// -----------------------------------------------------------------------------
// Which encoder a compression session got, for the in-process encoder
// (runtime/src/VideoEncoder.mm) and the helper (main.mm).
//
// With kVTVideoEncoderSpecification_EnableLowLatencyRateControl
// (encoder_low_latency = true), VideoToolbox picks its low-latency encoder,
// whose ID ends in ".rtvc". That encoder does not answer
// UsingHardwareAcceleratedVideoEncoder, and VTCopyVideoEncoderList does not
// list it, so asking only the property takes it for a software session: the
// in-process path then converted every frame to video range (about 100 ms) and
// the helper refused to start, which is why upstream reverted low-latency rate
// control in 03ffbdf. It runs on the hardware encoder. So a low-latency session
// counts as hardware when the property says so, when its EncoderID is a
// hardware encoder of the list, or when its EncoderID is a ".rtvc" one and the
// list has a hardware encoder for the codec in this process. Without low-latency
// rate control only the property counts, as before.
//
// Header-only, system frameworks only, so the helper stays a single translation
// unit with no runtime dependencies.
// -----------------------------------------------------------------------------

#include <CoreFoundation/CoreFoundation.h>
#include <VideoToolbox/VideoToolbox.h>

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

namespace oxrsys::encoder_hardware
{

inline bool IsLowLatencyEncoderId(const std::string& encoderId)
{
    static const std::string suffix = ".rtvc";
    return encoderId.size() > suffix.size() &&
           encoderId.compare(encoderId.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// The decision, without VideoToolbox. usingHardware is the session's answer to
// UsingHardwareAcceleratedVideoEncoder, empty when it gave none.
// hardwareEncoderIds: the IDs VTCopyVideoEncoderList marks IsHardwareAccelerated
// for the session's codec.
inline bool SessionIsHardware(std::optional<bool> usingHardware, const std::string& encoderId,
                              const std::vector<std::string>& hardwareEncoderIds, bool lowLatency)
{
    if (usingHardware.value_or(false))
    {
        return true;
    }
    if (!lowLatency || encoderId.empty())
    {
        return false;
    }
    if (std::find(hardwareEncoderIds.begin(), hardwareEncoderIds.end(), encoderId) != hardwareEncoderIds.end())
    {
        return true;
    }
    return !hardwareEncoderIds.empty() && IsLowLatencyEncoderId(encoderId);
}

inline std::string ToStdString(CFStringRef value)
{
    if (value == nullptr)
    {
        return {};
    }
    char buffer[512] = {};
    if (!CFStringGetCString(value, buffer, sizeof(buffer), kCFStringEncodingUTF8))
    {
        return {};
    }
    return buffer;
}

inline std::vector<std::string> HardwareEncoderIds(CMVideoCodecType codecType)
{
    std::vector<std::string> ids;
    CFArrayRef list = nullptr;
    if (VTCopyVideoEncoderList(nullptr, &list) != noErr || list == nullptr)
    {
        return ids;
    }
    for (CFIndex i = 0; i < CFArrayGetCount(list); i++)
    {
        auto entry = (CFDictionaryRef)CFArrayGetValueAtIndex(list, i);
        auto codec = (CFNumberRef)CFDictionaryGetValue(entry, kVTVideoEncoderList_CodecType);
        auto hardware = (CFBooleanRef)CFDictionaryGetValue(entry, kVTVideoEncoderList_IsHardwareAccelerated);
        auto id = (CFStringRef)CFDictionaryGetValue(entry, kVTVideoEncoderList_EncoderID);
        int32_t codecValue = 0;
        if (codec == nullptr || !CFNumberGetValue(codec, kCFNumberSInt32Type, &codecValue) ||
            (CMVideoCodecType)codecValue != codecType || hardware == nullptr || !CFBooleanGetValue(hardware))
        {
            continue;
        }
        ids.push_back(ToStdString(id));
    }
    CFRelease(list);
    return ids;
}

struct SessionEncoder
{
    std::string encoderId;              // empty when the session did not say
    std::optional<bool> usingHardware;  // UsingHardwareAcceleratedVideoEncoder, empty when not answered
    bool hardware = false;              // SessionIsHardware
};

inline SessionEncoder IdentifySessionEncoder(VTCompressionSessionRef session, CMVideoCodecType codecType,
                                             bool lowLatency)
{
    SessionEncoder result;
    if (session == nullptr)
    {
        return result;
    }
    CFStringRef id = nullptr;
    if (VTSessionCopyProperty(session, kVTCompressionPropertyKey_EncoderID, kCFAllocatorDefault, &id) == noErr &&
        id != nullptr)
    {
        result.encoderId = ToStdString(id);
        CFRelease(id);
    }
    CFBooleanRef usingHardware = nullptr;
    if (VTSessionCopyProperty(session, kVTCompressionPropertyKey_UsingHardwareAcceleratedVideoEncoder,
                              kCFAllocatorDefault, &usingHardware) == noErr &&
        usingHardware != nullptr)
    {
        result.usingHardware = CFBooleanGetValue(usingHardware);
        CFRelease(usingHardware);
    }
    result.hardware = SessionIsHardware(result.usingHardware, result.encoderId,
                                        lowLatency ? HardwareEncoderIds(codecType) : std::vector<std::string>{},
                                        lowLatency);
    return result;
}

inline const char* DescribeUsingHardware(const std::optional<bool>& usingHardware)
{
    return !usingHardware.has_value() ? "no answer" : *usingHardware ? "yes" : "no";
}

} // namespace oxrsys::encoder_hardware
