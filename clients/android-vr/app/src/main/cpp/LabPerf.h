// SPDX-License-Identifier: MPL-2.0
// Lab options that cut the client's own work per refresh, so that the runtime can wake the app later.
//
// With an accepted order (a bench run) only the words in the file lab-perf.txt in the app's external files folder
// count: an option without its word is off, and without the file all are off. The file is read once at process start and
// kept, so that a series of bench runs uses the same options.
//
// Without an accepted order (everyday use, also after a refused one) the file is not read. Then samplephase is on, as
// in the runs that the figures of these builds come from, and every other option is off.
//
// One line of words, separated by spaces or commas:
//   cpu=save|low|high|boost  XR_EXT_performance_settings: level of the CPU (power savings, sustained low/high, boost)
//   gpu=save|low|high|boost  the same for the GPU
//   watch                    XR_EXT_performance_settings only to log the runtime's notifications, no level
//   fence                    the previous picture goes back to the decoder with a GPU fence, without glFinish
//   cache                    one EGLImage per decoder buffer, kept, instead of one per picture
//   thread                   XR_KHR_android_thread_settings: the frame loop's thread is the renderer's main thread
//   surface                  the decoder writes into a surface swapchain that the compositor reads at composition
//                            (LabSurface.h); refused without its extensions
//   metrics                  XR_META_performance_metrics: the runtime's counters with every stats line
//   allow3dof                with the path: tracked orientation is enough (Quest after a sleep, 3DOF). Steady,
//                            TrackingLost and the movement stop then judge the position only while it is tracked
//                            and the orientation always (10 and 30 degrees stay). Logs "LAB tracking 3DOF|6DOF:
//                            view_state_flags <n>" whenever it changes
//   colourspace=default|rec709|p3|rec2020
//                            XR_FB_color_space: what the headset is told that the pictures' colours mean, instead of
//                            rec709, which every start says without this word (XrApp::TellColourSpace). default tells
//                            it nothing: the look before that, to compare with. Also logs what the headset lists
//   yuvmatrix                once, on one picture of the warm-up: logs which matrix (BT.601 or BT.709) the GPU's driver
//                            takes for the decoder's pictures, from 256 points of it (LabYuvFit.h). It needs a picture
//                            with colours; with surface the app has no picture to read. Nothing of the picture is kept
//   lead=<ms>                surface: the model's latch this many whole ms (0 to 20) before the display time, not 4
//   samplephase              asks the Mac for its pose-read phase (SamplePhase.h) and sends one tracking sample of each
//                            refresh to arrive just before that read; a Mac without sample_phase sends nothing, and the
//                            samples stay evenly spaced
//   p1 = cpu=high gpu=high   p1boost = cpu=boost gpu=boost   p2 = fence cache   p3 = thread
// A word that is not in this list refuses the whole file: then nothing is changed.

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace lab
{

// The word colourspace=. LabPerf knows no OpenXR: XrApp turns these into its XrColorSpaceFB.
enum class ColourSpace
{
    NotAsked, // no word: BT.709, as in every start
    Default,  // the headset's own choice: nothing is set
    Rec709,
    P3,
    Rec2020,
};

struct PerfOptions
{
    // XrPerfSettingsLevelEXT: 0 power savings, 25 sustained low, 50 sustained high, 75 boost. -1: not set.
    int cpuLevel = -1;
    int gpuLevel = -1;
    bool watch = false;
    bool fence = false;
    bool cache = false;
    bool thread = false;
    bool surface = false;
    bool metrics = false;
    bool samplePhase = false;
    bool allow3dof = false;
    bool audioExclusive = false; // headset_audio: AAudio's exclusive mode instead of the shared one
    bool yuvMatrix = false;
    int latchLeadMs = -1; // lead=<ms>; -1: not set
    ColourSpace colourSpace = ColourSpace::NotAsked;

    bool UsesPerfSettings() const { return watch || cpuLevel >= 0 || gpuLevel >= 0; }
    // "cpu=high gpu=high fence cache", or "none".
    std::string Describe() const;
};

// Text of the file. False and a reason for a word that is not known; then *options is left as it was.
bool ParsePerfOptions(const std::string& text, PerfOptions* options, std::string* reason);

enum class PerfFileResult
{
    None,
    Refused,
    Accepted,
};
// Reads the file, and does not delete it.
PerfFileResult ReadPerfOptions(const char* file, PerfOptions* options, std::string* reason);

// The options of this process. One of these two once at process start, before XrApp starts; Perf() from then on.
void TakePerfOptions(const char* filesFolder); // with an accepted order
void UseEverydayOptions();                     // without one
const PerfOptions& Perf();
const char* PerfLevelName(int level);
const char* ColourSpaceName(ColourSpace space); // as in the word

// Times of the client's own work, a log line every few seconds: what the options change, next to the records.
class PerfStats
{
public:
    enum Series
    {
        WakeToEnd, // xrWaitFrame returned -> xrEndFrame returned, refreshes that were drawn
        Render,    // RenderFrame
        Acquire,   // AcquireFrame of a new picture, with the wait for the GPU before the previous picture goes back
        Import,    // the new picture made the video texture: EGLImage made or taken from the cache, and bound
        kSeriesCount,
    };

    void Add(Series series, int64_t ns)
    {
        if (ns >= 0 && values_[series].size() < kMaxValues)
        {
            values_[series].push_back(ns);
        }
    }
    void CountImageMade() { ++imagesMade_; }
    void CountImageReused() { ++imagesReused_; }
    void CountFence(bool made) { ++(made ? fences_ : fenceFailures_); }

    // True once per periodNs of nowNs, not at the first call.
    bool Due(int64_t nowNs, int64_t periodNs);
    // "wake_end_us=p50/p90/max n=N ... images_made=N images_reused=N fences=N fence_failures=N", in microseconds;
    // starts again from nothing.
    std::string Report();

private:
    static constexpr size_t kMaxValues = 4096;
    std::vector<int64_t> values_[kSeriesCount];
    uint32_t imagesMade_ = 0;
    uint32_t imagesReused_ = 0;
    uint32_t fences_ = 0;
    uint32_t fenceFailures_ = 0;
    int64_t nextNs_ = 0;
};

} // namespace lab
