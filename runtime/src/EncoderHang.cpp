// SPDX-License-Identifier: MPL-2.0

#include "EncoderHang.h"

#include "Config.h"

#include <spdlog/spdlog.h>

#include <dlfcn.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <mach-o/loader.h>
#include <pthread.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <system_error>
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

SleepLog& ProcessSleepLog()
{
    static SleepLog* const log = new SleepLog(); // as ProcessWatch
    return *log;
}

void Write(const std::optional<SleepLog::Line>& line)
{
    if (!line)
    {
        return;
    }
    if (line->back)
    {
        spdlog::info("EncoderHang: the Mac slept with {} pictures in the encoder; all were given back within {} ms of waking, {} "
                     "of them not encoded", line->pictures, line->awakeMs, line->failed);
    }
    else
    {
        spdlog::warn("EncoderHang: the Mac slept with {} pictures in the encoder; not all were given back {} ms after waking",
                     line->pictures, line->awakeMs);
    }
}

// The session calls back into this code, also after the application has unloaded it.
void KeepLibraryLoaded()
{
    if (void (*const hook)() = LoaderHookForTesting())
    {
        hook();
    }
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

Place& ProcessPlace()
{
    static Place* const place = new Place(ProcessWatch(), [] { return MayOpenSession(); }, [] { Hangs(); },
                                          std::chrono::milliseconds(100), MarkerDirectory());
    return *place;
}
} // namespace

Watch& ProcessWatch()
{
    static Watch* const watch = new Watch({}, SleptNs);
    return *watch;
}

std::atomic<void (*)(Worker)>& LaunchHookForTesting()
{
    static std::atomic<void (*)(Worker)> hook{nullptr};
    return hook;
}

std::atomic<uint64_t (*)(int)>& ClockHookForTesting()
{
    static std::atomic<uint64_t (*)(int)> hook{nullptr};
    return hook;
}

static int64_t ReadClock(clockid_t clock)
{
    const auto hook = ClockHookForTesting().load();
    return static_cast<int64_t>(hook ? hook(clock) : clock_gettime_nsec_np(clock));
}

int64_t NowNs()
{
    return ReadClock(CLOCK_UPTIME_RAW);
}

int64_t SleptNs()
{
    // The first of the two clocks goes on while the Mac sleeps.
    const int64_t continuous = ReadClock(CLOCK_MONOTONIC_RAW);
    return continuous - NowNs();
}

std::atomic<void (*)()>& PictureInHookForTesting()
{
    static std::atomic<void (*)()> hook{nullptr};
    return hook;
}

std::atomic<void (*)()>& ClosingHookForTesting()
{
    static std::atomic<void (*)()> hook{nullptr};
    return hook;
}

std::atomic<void (*)()>& LoaderHookForTesting()
{
    static std::atomic<void (*)()> hook{nullptr};
    return hook;
}

uint64_t PictureIn()
{
    if (void (*const hook)() = PictureInHookForTesting())
    {
        hook();
    }
    const uint64_t number = ProcessWatch().Submitted(NowNs());
    ProcessSleepLog().Submitted(number, NowNs(), SleptNs());
    return number;
}

void PictureOut(uint64_t number, bool encoded)
{
    if (encoded)
    {
        ProcessWatch().EncodedPicture();
    }
    ProcessWatch().Answered(number, NowNs(), encoded);
    Write(ProcessSleepLog().Answered(number, NowNs(), SleptNs(), encoded));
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
    static std::atomic<unsigned> writes{0}; // each has a file of its own: two reporters must not rename each other's
    const std::string path = MarkerPath(directory);
    const std::string fresh = path + "." + std::to_string(getpid()) + "." + std::to_string(++writes);
    std::ofstream file(fresh, std::ios::trunc);
    file << bootId << ' ' << static_cast<long long>(getpid()) << '\n'
         << kMessage << "\nThis file has no effect after a restart. To stream again without one, delete it; a second hang "
         << "crashed the Mac on 23 December 2026.\n";
    file.close();
    if (file)
    {
        std::filesystem::rename(fresh, path, error);
    }
    if (!file || error)
    {
        spdlog::warn("EncoderHang: could not write {}", path);
        std::filesystem::remove(fresh, error);
    }
}

bool Hung(Watch& watch, const std::string& directory, int64_t nowNs)
{
    const bool hung = watch.Hung(nowNs);
    for (Watch::Change change = watch.TakeChange(); change != Watch::Change::None; change = watch.TakeChange())
    {
        if (change == Watch::Change::Hung)
        {
            WriteMarker(directory, BootId());
            spdlog::error("EncoderHang: {}", kMessage);
        }
        else
        {
            spdlog::warn("EncoderHang: the encoder has answered after all; the session that is open goes on");
        }
    }
    return hung;
}

bool MayOpenSession(Watch& watch, const std::string& directory, const std::string& bootId, int64_t nowNs)
{
    if (Hung(watch, directory, nowNs) || watch.Late(nowNs))
    {
        return false;
    }
    if (watch.LateStop())
    {
        return false; // EndSetup logged the reason once
    }
    if (watch.OpensNoMore())
    {
        static std::atomic<bool> told{false};
        if (!told.exchange(true))
        {
            spdlog::error("EncoderHang: no new encoder session in this process any more: the encoder had stopped answering, or "
                          "a session was left open. Restart the application.");
        }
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

void LeftBehind(Watch& watch)
{
    watch.OpenNoMore();
    watch.KeepPlace();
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

void PauseBeforeRetry()
{
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

void HoldBeforeEnd(Watch& watch)
{
    const int64_t from = watch.Seal();
    // Local work may never return. Bound this decision loop independently of
    // the full hold below, which starts only at a diagnosed hardware hang.
    for (;;)
    {
        const int64_t now = NowNs();
        const int64_t waited = now - from;
        // A driver call starting just before the local limit still needs a decision.
        if (!watch.Undecided(now, waited < 240'000'000'000))
        {
            break;
        }
        if (waited >= 2'000'000'000 && watch.ClaimWaitWarning())
        {
            constexpr const char* message = "Still waiting for video work to finish. Please leave the application open.";
            std::fputs(message, stderr);
            std::fputc('\n', stderr);
            std::fflush(stderr);
            if (const auto report = reportExitWait.load())
            {
                report(message);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (watch.Outstanding())
    {
        KeepLibraryLoaded(); // for what comes back later than this
    }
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

// Never unlink or rename the inode. The kernel drops ownership on last close, even on _exit.
// The hang marker has a different lifetime and is still checked after acquisition.
const char* Place::LockDevice()
{
    if (!directory_)
    {
        return nullptr;
    }
    std::error_code error;
    std::filesystem::create_directories(*directory_, error);
    if (!error)
    {
        const auto path = *directory_ + "/encoder.lock";
        const int fd = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK, 0600);
        if (fd >= 0)
        {
            struct stat info{};
            if (fstat(fd, &info) == 0 && S_ISREG(info.st_mode))
            {
                if (flock(fd, LOCK_EX | LOCK_NB) == 0)
                {
                    device_ = fd;
                    return nullptr;
                }
                if (errno == EWOULDBLOCK)
                {
                    close(fd);
                    return "Another app is using the headset. Quit that application normally, do not force it.";
                }
            }
            close(fd);
        }
    }
    return "The application could not check whether the headset's encoder is free. Check access to the OXRSys folder.";
}

void Place::Release(uint64_t number)
{
    if (watch_.FreePlace(number) && device_ >= 0)
    {
        close(std::exchange(device_, -1));
    }
}

uint64_t Place::Take(const char** lockError)
{
    if (lockError)
    {
        *lockError = nullptr;
    }
    std::unique_lock<std::mutex> lock(threadMutex_, std::try_to_lock);
    if (!lock)
    {
        return 0;
    }
    // First the place, then the questions: from here on nobody else can open a session whose hang would come after the answer.
    const uint64_t number = watch_.TakePlace();
    if (number == 0)
    {
        if (mayOpen_()) // otherwise it has said why
        {
            spdlog::warn("EncoderHang: no second encoder session: another one of this process is still open");
        }
        return 0;
    }
    if (const char* error = LockDevice())
    {
        if (lockError)
        {
            *lockError = error;
        }
        spdlog::warn("EncoderHang: {}", error);
        Release(number);
        return 0;
    }
    if (!mayOpen_())
    {
        Release(number);
        return 0;
    }
    try
    {
        if (const auto hook = LaunchHookForTesting().load())
        {
            hook(Worker::Watcher);
        }
        thread_ = std::thread([this] { LookUntilStopped(); });
    }
    catch (const std::system_error& error)
    {
        spdlog::error("EncoderHang: no encoder session, for nothing would watch it: {}", error.what());
        Release(number);
        return 0;
    }
    return number;
}

std::atomic<void (*)(Place&, uint64_t)>& Place::ReturnHookForTesting()
{
    static std::atomic<void (*)(Place&, uint64_t)> hook{nullptr};
    return hook;
}

void Place::GiveBack(uint64_t number)
{
    if (!number)
    {
        return;
    }
    if (const auto hook = ReturnHookForTesting().exchange(nullptr))
    {
        hook(*this, number);
    }
    // Validate under the same lock as start and join. A delayed duplicate cannot join a successor.
    std::lock_guard<std::mutex> lock(threadMutex_);
    if (!watch_.MayFreePlace(number))
    {
        return;
    }
    JoinLocked();
    look_(); // a hang that the thread did not get to tell
    Release(number);
}

void Place::StopLooking()
{
    std::lock_guard<std::mutex> lock(threadMutex_);
    watch_.Seal();
    JoinLocked();
}

void Place::JoinLocked()
{
    if (!thread_.joinable())
    {
        return;
    }
    {
        std::lock_guard<std::mutex> stopLock(stopMutex_);
        stop_ = true;
    }
    stopChanged_.notify_all();
    thread_.join();
    stop_ = false;
}

void Place::LookUntilStopped()
{
    pthread_setname_np("oxrsys encoder watch");
    std::unique_lock<std::mutex> lock(stopMutex_);
    while (!stopChanged_.wait_for(lock, interval_, [this] { return stop_; }))
    {
        lock.unlock();
        look_();
        lock.lock();
    }
}

bool Reservation::Take()
{
    GiveBack();
    const char* error = nullptr;
    number_ = ProcessPlace().Take(&error);
    lockError_ = error;
    return number_ != 0;
}

void Reservation::GiveBack()
{
    ProcessPlace().GiveBack(number_.exchange(0));
}

void StopWatching()
{
    ProcessPlace().StopLooking();
}

void ForgetForTesting()
{
    ProcessPlace().ResetForTesting();
}

void Place::ResetForTesting()
{
    std::lock_guard<std::mutex> lock(threadMutex_);
    JoinLocked();
    if (device_ >= 0)
    {
        close(std::exchange(device_, -1));
    }
    watch_.ForgetForTesting();
}

const std::string& MarkerDirectory()
{
    // A copy that outlives Config: destructors at the end of the process still ask. VideoEncoder::Initialize asks first.
    static const std::string* const directory = new std::string(Config::Get().appSupportDir);
    return *directory;
}

bool Hangs()
{
    Write(ProcessSleepLog().Look(NowNs(), SleptNs()));
    return Hung(ProcessWatch(), MarkerDirectory(), NowNs());
}

bool IsLate()
{
    const bool late = ProcessWatch().Late(NowNs());
    return Hangs() || late; // in this order: a hang that the first question finds is told by the second
}

bool MayOpenSession()
{
    return MayOpenSession(ProcessWatch(), MarkerDirectory(), BootId(), NowNs());
}
} // namespace oxrsys::encoder_hang
