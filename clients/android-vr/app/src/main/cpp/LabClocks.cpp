// SPDX-License-Identifier: MPL-2.0

#include "LabClocks.h"

#include <algorithm>
#include <android/log.h>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>

#define LOG_TAG "OXRSys-Lab"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

namespace lab
{

namespace
{

std::string ErrnoName(int error)
{
    switch (error)
    {
    case EACCES: return "EACCES";
    case ENOENT: return "ENOENT";
    case EPERM: return "EPERM";
    case ENOTDIR: return "ENOTDIR";
    case EIO: return "EIO";
    default: return "errno" + std::to_string(error);
    }
}

const char* LevelName(int level)
{
    switch (level)
    {
    case 0: return "save";
    case 25: return "low";
    case 50: return "high";
    case 75: return "boost";
    default: return "?";
    }
}

char NoticeLetter(int level)
{
    switch (level)
    {
    case 0: return 'n';
    case 25: return 'w';
    case 75: return 'i';
    default: return '-';
    }
}

int64_t SteadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace

ClockLog::ClockLog(std::string root) : root_(std::move(root)) {}

ClockLog::~ClockLog()
{
    Stop();
    for (Source& source : sources_)
    {
        if (source.fd >= 0)
        {
            close(source.fd);
        }
    }
}

void ClockLog::AddFirstReadable(const std::string& key, const std::vector<std::string>& paths)
{
    for (const std::string& path : paths)
    {
        const int fd = open((root_ + path).c_str(), O_RDONLY | O_CLOEXEC);
        int error = errno;
        if (fd >= 0)
        {
            char probe[64];
            const ssize_t got = pread(fd, probe, sizeof(probe), 0);
            if (got > 0)
            {
                sources_.push_back({key, path, fd});
                return;
            }
            error = got < 0 ? errno : EIO; // EIO: empty
        }
        if (fd >= 0)
        {
            close(fd);
        }
        unreadable_ += " " + path + ":" + ErrnoName(error);
    }
    sources_.push_back({key, "", -1});
}

std::string ClockLog::Probe()
{
    if (probed_)
    {
        return "";
    }
    probed_ = true;
    AddFirstReadable("gpu_hz", {"/sys/class/kgsl/kgsl-3d0/gpuclk", "/sys/class/kgsl/kgsl-3d0/devfreq/cur_freq"});
    AddFirstReadable("gpu_busy_pct", {"/sys/class/kgsl/kgsl-3d0/gpu_busy_percentage"});
    const std::string policies = "/sys/devices/system/cpu/cpufreq";
    std::vector<int> found;
    if (DIR* dir = opendir((root_ + policies).c_str()))
    {
        while (const dirent* entry = readdir(dir))
        {
            const std::string name = entry->d_name;
            if (name.rfind("policy", 0) == 0 && name.size() > 6 && name.size() <= 9 &&
                name.find_first_not_of("0123456789", 6) == std::string::npos)
            {
                found.push_back(std::atoi(name.c_str() + 6));
            }
        }
        closedir(dir);
    }
    else
    {
        unreadable_ += " " + policies + ":" + ErrnoName(errno);
    }
    std::sort(found.begin(), found.end());
    for (int policy : found)
    {
        AddFirstReadable("cpu" + std::to_string(policy) + "_khz",
                         {policies + "/policy" + std::to_string(policy) + "/scaling_cur_freq"});
    }
    std::string text;
    for (const Source& source : sources_)
    {
        if (source.fd >= 0)
        {
            text += (text.empty() ? "" : " ") + source.key + "=" + source.path;
        }
    }
    if (text.empty())
    {
        text = "none";
    }
    text += " unreadable:" + (unreadable_.empty() ? std::string(" none") : unreadable_);
    return text;
}

std::string ClockLog::ReadValue(const Source& source) const
{
    if (source.fd < 0)
    {
        return "-";
    }
    char buffer[64];
    const ssize_t got = pread(source.fd, buffer, sizeof(buffer) - 1, 0);
    if (got <= 0)
    {
        return "-";
    }
    size_t digits = 0;
    while (digits < static_cast<size_t>(got) && buffer[digits] >= '0' && buffer[digits] <= '9')
    {
        ++digits;
    }
    return digits == 0 ? "-" : std::string(buffer, digits);
}

void ClockLog::SetLevel(int domain, int level, int result)
{
    if (domain < 0 || domain > 1)
    {
        return;
    }
    levelResult_[domain] = result;
    level_[domain] = level;
}

void ClockLog::Notice(int domain, int subDomain, int toLevel)
{
    ++notices_;
    if (domain >= 0 && domain <= 1 && subDomain >= 1 && subDomain <= 3)
    {
        notice_[domain][subDomain - 1] = toLevel;
    }
}

std::string ClockLog::Line(int64_t steadyNs)
{
    std::string text = "steady_ms=" + std::to_string(steadyNs / 1000000) + " ext=" + (extension_ ? "on" : "off");
    static const char* const kDomains[2] = {"cpu", "gpu"};
    for (int domain = 0; domain < 2; ++domain)
    {
        const int level = level_[domain];
        const int result = levelResult_[domain];
        text += std::string(" ") + kDomains[domain] + "_level=" +
                (level == kUnset ? std::string("unset")
                 : result < 0    ? "failed:" + std::to_string(result)
                                 : std::string(LevelName(level)));
    }
    text += " notices=" + std::to_string(notices_.load());
    for (int domain = 0; domain < 2; ++domain)
    {
        text += std::string(" ") + kDomains[domain] + "_notice=";
        for (int sub = 0; sub < 3; ++sub)
        {
            text += (sub == 0 ? "" : "/") + std::string(1, NoticeLetter(notice_[domain][sub]));
        }
    }
    for (const Source& source : sources_)
    {
        text += " " + source.key + "=" + ReadValue(source);
    }
    return text;
}

void ClockLog::Start(int periodMs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (started_ || stop_)
    {
        return;
    }
    started_ = true;
    LOGI("LAB clocks sources: %s", Probe().c_str());
    thread_ = std::thread(&ClockLog::Loop, this, periodMs);
}

void ClockLog::Loop(int periodMs)
{
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;)
    {
        LOGI("LAB clocks v1 %s", Line(SteadyNowNs()).c_str());
        if (wake_.wait_for(lock, std::chrono::milliseconds(periodMs), [this] { return stop_; }))
        {
            LOGI("LAB clocks v1 %s", Line(SteadyNowNs()).c_str());
            return;
        }
    }
}

void ClockLog::Stop()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_.notify_all();
    if (thread_.joinable())
    {
        thread_.join();
    }
}

ClockLog& Clocks()
{
    static ClockLog log;
    return log;
}

} // namespace lab
