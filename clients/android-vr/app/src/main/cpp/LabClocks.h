// SPDX-License-Identifier: MPL-2.0
// Lab: once a second, the performance levels this app asked the runtime for, the runtime's XR_EXT_performance_settings
// notifications, and the clocks of the CPU and the GPU where the app may read them. Only in a lab run (accepted order),
// always, without a word in lab-perf.txt. A thread of its own reads the files, never the frame loop.
//
// Lines, all with the tag OXRSys-Lab:
//   LAB clocks sources: <key>=<path> ... unreadable: <path>:<errno name> ...
//       once at the start: which files the lines read, and which were tried and could not be opened (on the Quest
//       SELinux may refuse them to an app: EACCES). A key whose file is unreadable is "-" in every line.
//   LAB clocks v1 steady_ms=<n> ext=<on|off> cpu_level=<L> gpu_level=<L> notices=<n> cpu_notice=<c>/<r>/<t>
//       gpu_notice=<c>/<r>/<t> gpu_hz=<n|-> gpu_busy_pct=<n|-> cpu<k>_khz=<n|-> ...
//     steady_ms   CLOCK_MONOTONIC (steady_clock, as the records) in ms when the files were read
//     ext         XR_EXT_performance_settings enabled in this process (off: lab-perf.txt says nowatch, or the runtime
//                 lacks it; then no notices can come)
//     cpu_level   what this app asked with xrPerfSettingsSetPerformanceLevelEXT: unset (nothing asked: the runtime's
//     gpu_level   own choice), save, low, high, boost; failed:<XrResult> when the call failed. OpenXR cannot read the
//                 level back: this is the request, not the clock.
//     notices     XR_EXT_performance_settings notifications so far (each is also logged at once: "LAB perf notice:
//                 <cpu|gpu> <compositing|rendering|thermal> <from> -> <to>")
//     cpu_notice  the last notified level of each sub-domain, in the order compositing/rendering/thermal:
//     gpu_notice  n normal, w warning, i impaired, - none notified yet
//     gpu_hz      the GPU clock now: /sys/class/kgsl/kgsl-3d0/gpuclk, else kgsl-3d0/devfreq/cur_freq
//     gpu_busy_pct  /sys/class/kgsl/kgsl-3d0/gpu_busy_percentage
//     cpu<k>_khz  scaling_cur_freq of each cpufreq policy (k: policy<k>, its first CPU), in kHz
// Readers: grep 'LAB clocks v1 ' and split on spaces into key=value; keys may be added at the end, never renamed.

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lab
{

class ClockLog
{
public:
    // root: "" on the headset; the tests give a folder that stands for "/".
    explicit ClockLog(std::string root = "");
    ~ClockLog();

    // Finds the files, keeps them open, and returns the "sources" line's text (after "LAB clocks sources: ").
    std::string Probe();
    // The text of a line after "LAB clocks v1 ", read now.
    std::string Line(int64_t steadyNs);

    void SetExtension(bool enabled) { extension_ = enabled; }
    // domain 0 CPU, 1 GPU. level: XrPerfSettingsLevelEXT (0, 25, 50, 75); result: its XrResult.
    void SetLevel(int domain, int level, int result);
    // domain 0 CPU, 1 GPU; subDomain 1 compositing, 2 rendering, 3 thermal; toLevel XrPerfSettingsNotificationLevelEXT
    // (0 normal, 25 warning, 75 impaired). Others are counted, not kept.
    void Notice(int domain, int subDomain, int toLevel);

    // Logs the sources, then a line every periodMs until Stop (and one at Stop). Once; Start after Stop does nothing.
    void Start(int periodMs = 1000);
    void Stop();

private:
    struct Source
    {
        std::string key;
        std::string path; // as read: without the root
        int fd = -1;
    };
    static constexpr int kUnset = -1000000;

    void AddFirstReadable(const std::string& key, const std::vector<std::string>& paths);
    std::string ReadValue(const Source& source) const;
    void Loop(int periodMs);

    std::string root_;
    std::vector<Source> sources_;
    std::string unreadable_;
    bool probed_ = false;

    std::atomic<bool> extension_{false};
    std::atomic<int> level_[2] = {kUnset, kUnset};
    std::atomic<int> levelResult_[2] = {0, 0};
    std::atomic<int> notice_[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
    std::atomic<uint32_t> notices_{0};

    std::mutex mutex_;
    std::condition_variable wake_;
    bool stop_ = false;
    bool started_ = false;
    std::thread thread_;
};

// The process's log (root "").
ClockLog& Clocks();

} // namespace lab
