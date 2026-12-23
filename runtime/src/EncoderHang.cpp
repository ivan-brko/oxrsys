// SPDX-License-Identifier: MPL-2.0

#include "EncoderHang.h"

#include "Config.h"

#include <spdlog/spdlog.h>

#include <dlfcn.h>
#include <mach-o/loader.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>

namespace oxrsys::encoder_hang
{
namespace
{
struct Marker
{
    std::string bootId;
    long long processId = 0;
};

Marker ReadMarker(const std::string& directory)
{
    Marker marker;
    std::ifstream file(MarkerPath(directory));
    if (!(file >> marker.bootId >> marker.processId))
    {
        return {};
    }
    return marker;
}

// The session calls back into this code, also after the application has unloaded it.
void KeepLibraryLoaded()
{
    Dl_info library = {};
    if (dladdr(reinterpret_cast<const void*>(&KeepLibraryLoaded), &library) == 0 || library.dli_fname == nullptr ||
        library.dli_fbase == nullptr ||
        static_cast<const mach_header*>(library.dli_fbase)->filetype == MH_EXECUTE)
    {
        return;
    }
    if (dlopen(library.dli_fname, RTLD_LAZY | RTLD_NOLOAD | RTLD_NODELETE) == nullptr)
    {
        spdlog::warn("EncoderHang: the runtime could not be kept in memory");
    }
}
} // namespace

Watch& ProcessWatch()
{
    static Watch* const watch = new Watch();
    return *watch;
}

int64_t NowNs()
{
    return static_cast<int64_t>(clock_gettime_nsec_np(CLOCK_UPTIME_RAW));
}

std::string BootId()
{
    char value[64] = {};
    size_t size = sizeof(value) - 1;
    if (sysctlbyname("kern.bootsessionuuid", value, &size, nullptr, 0) != 0)
    {
        return {};
    }
    return value;
}

std::string MarkerPath(const std::string& directory)
{
    return (std::filesystem::path(directory) / "encoder-hung.txt").string();
}

bool MarkerCounts(const std::string& directory, const std::string& bootId)
{
    return !bootId.empty() && ReadMarker(directory).bootId == bootId;
}

void WriteMarker(const std::string& directory, const std::string& bootId)
{
    if (directory.empty() || bootId.empty())
    {
        return;
    }
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    std::ofstream file(MarkerPath(directory), std::ios::trunc);
    file << bootId << ' ' << static_cast<long long>(getpid()) << '\n'
         << kMessage << "\nThis file has no effect after a restart. To stream again without one, delete it; a second hang "
         << "crashed the Mac on 23 December 2026.\n";
    if (!file.flush())
    {
        spdlog::warn("EncoderHang: could not write {}", MarkerPath(directory));
    }
}

void RemoveMarker(const std::string& directory)
{
    if (ReadMarker(directory).processId == static_cast<long long>(getpid()))
    {
        std::error_code error;
        std::filesystem::remove(MarkerPath(directory), error);
    }
}

bool Hung(Watch& watch, const std::string& directory, int64_t nowNs)
{
    const bool hung = watch.Hung(nowNs);
    switch (watch.TakeChange())
    {
    case Watch::Change::Hung:
        spdlog::error("EncoderHang: {}", kMessage);
        WriteMarker(directory, BootId());
        KeepLibraryLoaded();
        break;
    case Watch::Change::Over:
        spdlog::warn("EncoderHang: the encoder has answered after all; streaming can go on");
        RemoveMarker(directory);
        break;
    case Watch::Change::None:
        break;
    }
    return hung;
}

bool MayOpenSession(Watch& watch, const std::string& directory, const std::string& bootId, int64_t nowNs)
{
    if (Hung(watch, directory, nowNs) || watch.Late(nowNs))
    {
        return false;
    }
    if (MarkerCounts(directory, bootId))
    {
        static std::atomic<bool> told{false};
        if (told.exchange(true))
        {
            return false;
        }
        spdlog::error("EncoderHang: another run saw the encoder hang since the Mac was started. {} ({})", kMessage,
                      MarkerPath(directory));
        return false;
    }
    return true;
}

void LeftBehind()
{
    spdlog::warn("EncoderHang: an encoder session did not close; it is left open in memory until the application ends");
    KeepLibraryLoaded();
}

std::atomic<bool>& LastTry()
{
    static std::atomic<bool> last{false};
    return last;
}

bool Retry::May(Watch& watch, const std::string& directory, const std::string& bootId, int64_t nowNs)
{
    if (nowNs < notBeforeNs_)
    {
        return false;
    }
    if (MayOpenSession(watch, directory, bootId, nowNs))
    {
        told_ = false;
        return true;
    }
    Failed(nowNs);
    if (!told_)
    {
        told_ = true;
        spdlog::warn("EncoderHang: a change that needs a new encoder session waits");
    }
    return false;
}

void HoldBeforeEnd(Watch& watch)
{
    const int64_t leftNs = watch.HoldLeftNs(NowNs());
    if (leftNs <= 0)
    {
        return;
    }
    std::fprintf(stderr, "OXRSys: the video encoder hangs. The application ends in %lld s at the latest; please do not force "
                 "it to quit.\n", static_cast<long long>(leftNs / 1'000'000'000 + 1));
    std::fflush(stderr);
    while (watch.HoldLeftNs(NowNs()) > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

const std::string& MarkerDirectory()
{
    // A copy that outlives Config: destructors at the end of the process still ask. VideoEncoder::Initialize asks first.
    static const std::string* const directory = new std::string(Config::Get().appSupportDir);
    return *directory;
}

bool Hangs()
{
    return Hung(ProcessWatch(), MarkerDirectory(), NowNs());
}

bool IsLate()
{
    return Hangs() || ProcessWatch().Late(NowNs());
}

bool MayOpenSession()
{
    return MayOpenSession(ProcessWatch(), MarkerDirectory(), BootId(), NowNs());
}
} // namespace oxrsys::encoder_hang
