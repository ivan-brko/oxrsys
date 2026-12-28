// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <spdlog/spdlog.h>

#include <atomic>

// What would open a second encoder beside the running one. This runtime has one place for a hardware session (EncoderHang.h),
// so none of these is done, whatever the settings say. Whoever wants one asks here first: the log then says once what is
// missing and why. If somebody forgets to ask, the place refuses the second session all the same.
namespace oxrsys::one_encoder
{
enum class Wish
{
    Renewal,           // encoder_renewal = true
    ResizeInStream,    // abr_mode = "full"
    AlphaInStream,     // the application's first picture with alpha while the stream runs
    HelperProcess      // encoder_helper
};

inline const char* WhyNot(Wish wish)
{
    switch (wish)
    {
    case Wish::Renewal:
        return "encoder_renewal has no effect: a slow encoder session is kept";
    case Wish::ResizeInStream:
        return "the size of the picture stays as it is while streaming (abr_mode = \"full\" changes only the bitrate)";
    case Wish::AlphaInStream:
        return "passthrough of the application is not available with this runtime; its picture goes on without alpha";
    case Wish::HelperProcess:
        return "the encoder helper process is not started; the picture is encoded in this process";
    }
    return "unknown wish";
}

// Asked only when somebody really wants it. The first refusal of each is logged.
inline bool Allowed(Wish wish)
{
    static std::atomic<unsigned> told{0};
    const unsigned bit = 1u << static_cast<unsigned>(wish);
    if ((told.fetch_or(bit) & bit) == 0)
    {
        spdlog::warn("OneEncoder: {}. Only one session of the Mac's encoder is open at a time.", WhyNot(wish));
    }
    return false;
}
} // namespace oxrsys::one_encoder
