// SPDX-License-Identifier: MPL-2.0

#include "LabPerf.h"

#include <algorithm>
#include <android/log.h>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>

#define LOG_TAG "OXRSys-Lab"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace lab
{

namespace
{

constexpr size_t kMaxFileBytes = 256;

PerfOptions& Options()
{
    static PerfOptions options;
    return options;
}

int LevelOf(const std::string& name)
{
    if (name == "save") return 0;
    if (name == "low") return 25;
    if (name == "high") return 50;
    if (name == "boost") return 75;
    return -1;
}

bool TakeWord(const std::string& word, PerfOptions* options)
{
    if (word.rfind("colourspace=", 0) == 0)
    {
        for (const ColourSpace space : {ColourSpace::Default, ColourSpace::Rec709, ColourSpace::P3, ColourSpace::Rec2020})
        {
            if (word.substr(12) == ColourSpaceName(space))
            {
                options->colourSpace = space;
                return true;
            }
        }
        return false;
    }
    if (word.rfind("cpu=", 0) == 0 || word.rfind("gpu=", 0) == 0)
    {
        const int level = LevelOf(word.substr(4));
        (word[0] == 'c' ? options->cpuLevel : options->gpuLevel) = level;
        return level >= 0;
    }
    if (word.rfind("lead=", 0) == 0)
    {
        const std::string ms = word.substr(5);
        if (ms.empty() || ms.size() > 2 || ms.find_first_not_of("0123456789") != std::string::npos ||
            std::stoi(ms) > 20)
        {
            return false;
        }
        options->latchLeadMs = std::stoi(ms);
        return true;
    }
    if (word == "p1" || word == "p1boost")
    {
        options->cpuLevel = options->gpuLevel = word == "p1" ? 50 : 75;
        return true;
    }
    if (word == "p2")
    {
        options->fence = options->cache = true;
        return true;
    }
    bool* flag = word == "watch"    ? &options->watch
                 : word == "fence"  ? &options->fence
                 : word == "cache"  ? &options->cache
                 : word == "thread" ? &options->thread
                 : word == "surface" ? &options->surface
                 : word == "metrics" ? &options->metrics
                 : word == "samplephase" ? &options->samplePhase
                 : word == "allow3dof" ? &options->allow3dof
                 : word == "audioexclusive" ? &options->audioExclusive
                 : word == "yuvmatrix" ? &options->yuvMatrix
                 : word == "p3"     ? &options->thread
                                    : nullptr;
    if (flag == nullptr)
    {
        return false;
    }
    *flag = true;
    return true;
}

} // namespace

const char* PerfLevelName(int level)
{
    switch (level)
    {
    case 0: return "save";
    case 25: return "low";
    case 50: return "high";
    case 75: return "boost";
    default: return "unset";
    }
}

const char* ColourSpaceName(ColourSpace space)
{
    switch (space)
    {
    case ColourSpace::Default: return "default";
    case ColourSpace::Rec709: return "rec709";
    case ColourSpace::P3: return "p3";
    case ColourSpace::Rec2020: return "rec2020";
    case ColourSpace::NotAsked: break;
    }
    return "unset";
}

std::string PerfOptions::Describe() const
{
    std::string text;
    const auto add = [&text](const std::string& word) { text += (text.empty() ? "" : " ") + word; };
    if (cpuLevel >= 0) add(std::string("cpu=") + PerfLevelName(cpuLevel));
    if (gpuLevel >= 0) add(std::string("gpu=") + PerfLevelName(gpuLevel));
    if (watch) add("watch");
    if (fence) add("fence");
    if (cache) add("cache");
    if (thread) add("thread");
    if (surface) add("surface");
    if (metrics) add("metrics");
    if (samplePhase) add("samplephase");
    if (allow3dof) add("allow3dof");
    if (audioExclusive) add("audioexclusive");
    if (yuvMatrix) add("yuvmatrix");
    if (colourSpace != ColourSpace::NotAsked) add(std::string("colourspace=") + ColourSpaceName(colourSpace));
    if (latchLeadMs >= 0) add("lead=" + std::to_string(latchLeadMs));
    return text.empty() ? "none" : text;
}

bool ParsePerfOptions(const std::string& text, PerfOptions* options, std::string* reason)
{
    PerfOptions parsed;
    size_t at = 0;
    while (at < text.size())
    {
        const size_t start = text.find_first_not_of(" ,\t\r\n", at);
        if (start == std::string::npos)
        {
            break;
        }
        const size_t end = std::min(text.find_first_of(" ,\t\r\n", start), text.size());
        const std::string word = text.substr(start, end - start);
        if (!TakeWord(word, &parsed))
        {
            *reason = "unknown word '" + word.substr(0, 32) + "'";
            return false;
        }
        at = end;
    }
    *options = parsed;
    return true;
}

PerfFileResult ReadPerfOptions(const char* file, PerfOptions* options, std::string* reason)
{
    const int opened = open(file, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (opened < 0)
    {
        if (errno == ENOENT)
        {
            return PerfFileResult::None;
        }
        *reason = "cannot be opened";
        return PerfFileResult::Refused;
    }
    char buffer[kMaxFileBytes + 1];
    size_t size = 0;
    bool failed = false;
    while (size < sizeof(buffer))
    {
        const ssize_t got = read(opened, buffer + size, sizeof(buffer) - size);
        if (got < 0 && errno == EINTR)
        {
            continue;
        }
        if (got <= 0)
        {
            failed = got < 0;
            break;
        }
        size += static_cast<size_t>(got);
    }
    close(opened);
    if (failed || size > kMaxFileBytes)
    {
        *reason = failed ? "cannot be read" : "too long";
        return PerfFileResult::Refused;
    }
    return ParsePerfOptions(std::string(buffer, size), options, reason) ? PerfFileResult::Accepted
                                                                       : PerfFileResult::Refused;
}

void TakePerfOptions(const char* filesFolder)
{
    if (filesFolder == nullptr)
    {
        return;
    }
    std::string reason;
    const std::string file = std::string(filesFolder) + "/lab-perf.txt";
    switch (ReadPerfOptions(file.c_str(), &Options(), &reason))
    {
    case PerfFileResult::None:
        LOGI("LAB perf options: none (no lab-perf.txt)");
        break;
    case PerfFileResult::Refused:
        Options() = {};
        LOGE("LAB perf options refused: %s; none used", reason.c_str());
        break;
    case PerfFileResult::Accepted:
        LOGI("LAB perf options: %s", Options().Describe().c_str());
        break;
    }
}

void UseEverydayOptions()
{
    Options() = {};
    Options().samplePhase = true;
    LOGI("LAB everyday: %s on (no accepted order)", Options().Describe().c_str());
}

const PerfOptions& Perf() { return Options(); }

bool PerfStats::Due(int64_t nowNs, int64_t periodNs)
{
    if (nextNs_ == 0)
    {
        nextNs_ = nowNs + periodNs;
        return false;
    }
    if (nowNs < nextNs_)
    {
        return false;
    }
    nextNs_ = nowNs + periodNs;
    return true;
}

std::string PerfStats::Report()
{
    static const char* const kNames[kSeriesCount] = {"wake_end_us", "render_us", "acquire_us", "import_us"};
    std::string text;
    char part[96];
    for (int series = 0; series < kSeriesCount; ++series)
    {
        std::vector<int64_t>& values = values_[series];
        if (values.empty())
        {
            std::snprintf(part, sizeof(part), "%s%s=-", text.empty() ? "" : " ", kNames[series]);
        }
        else
        {
            std::sort(values.begin(), values.end());
            const auto at = [&values](size_t percent) { return values[(values.size() - 1) * percent / 100] / 1000; };
            std::snprintf(part, sizeof(part), "%s%s=%lld/%lld/%lld n=%zu", text.empty() ? "" : " ", kNames[series],
                          static_cast<long long>(at(50)), static_cast<long long>(at(90)),
                          static_cast<long long>(values.back() / 1000), values.size());
        }
        text += part;
        values.clear();
    }
    std::snprintf(part, sizeof(part), " images_made=%u images_reused=%u fences=%u fence_failures=%u", imagesMade_,
                  imagesReused_, fences_, fenceFailures_);
    text += part;
    imagesMade_ = imagesReused_ = fences_ = fenceFailures_ = 0;
    return text;
}

} // namespace lab
