// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

// The Mac's hardware encoder can stop answering for good ("PIPE HANG" in the kernel log). On 23 December 2026 a process ended
// about 5 s after such a hang and 7 s later the kernel panicked in the encoder's driver; another one that stayed almost
// 4 minutes and ended then did no harm. So after a hang the runtime asks the encoder for nothing more: no picture, no new
// rate, no new session by any way, and it does not close the hanging session or its helper either. The application goes on and
// can save its work; only its end is held back until holdNs after the hang. If the pictures come back after all, the session
// that is open goes on, but this process opens no other one until it ends: one that was left behind may still be open.
//
// There is one place for a session of the hardware encoder in the process (class Place). A session is made, used and closed
// only by who has it, so that no session can be opened beside another one whose hang comes a moment later. While the place is
// taken a thread of its own looks every 100 ms. So a hang is told and marked also when no picture comes any more: during the
// setup, while a session closes, after the headset has gone. This has a price: if macOS loses a picture while the Mac sleeps,
// that is a hang 2 s after waking, also with no headset there, and the marker stops every start until the Mac is restarted.
// That is the safe side. The time asleep itself does not count (NowNs).
namespace oxrsys::encoder_hang
{
struct Settings
{
    int64_t lateNs = 500'000'000;    // one picture waits this long: open no session, change no rate, close nothing yet
    int64_t hungNs = 2'000'000'000;  // and this long: hung. Usual are 7 ms, 340 in the worst slow state measured
    // The time between two looks counts at most this much, so that a debugger's stop of the whole process is no hang.
    int64_t maxStepNs = 600'000'000;
    int64_t holdNs = 240'000'000'000;
};

// Awake time in nanoseconds.
int64_t NowNs();
// Registered by the Mac status writer when the application starts.
inline std::atomic<void (*)(const char*)> reportExitWait{nullptr};

// Driver calls and outstanding pictures for all encoders in this process. Any thread.
class Watch
{
public:
    enum class Change { None, Hung, Over };

    explicit Watch(const Settings& settings = {}, int64_t (*slept)() = nullptr)
        : settings_(settings), slept_(slept) {}

    // Seal and Admit share a lock. A granted submit can still publish its callback ticket
    // after Seal, while the independent call ticket covers the handoff through return.
    int64_t Seal()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!sealed_)
        {
            sealed_ = true;
            sealedAt_ = NowNs();
        }
        return sealedAt_;
    }
    bool ClaimWaitWarning()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return !std::exchange(warned_, true);
    }
    uint64_t Admit(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (sealed_)
        {
            return 0;
        }
        Look(nowNs);
        calls_.try_emplace(++last_);
        return last_;
    }
    // Admission lasts through return, but only time spent in the driver is charged.
    // The setup remembers a late list/create across local work and the retry gate.
    void Timing(uint64_t number, int64_t nowNs, bool running, bool newOperation = false)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        auto& call = calls_.at(number);
        if (newOperation)
        {
            call.elapsed = 0;
        }
        call.running = running;
        call.last = nowNs;
    }
    uint64_t Submitted(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        return Register(nowNs);
    }

private:
    uint64_t Register(int64_t nowNs)
    {
        if (pictures_.empty())
        {
            Restart(nowNs);
        }
        pictures_.insert(++last_);
        return last_;
    }

public:
    // The encoder gave the picture back (encoded or not), or it never got it. When every picture that waited comes back
    // encoded, the encoder was only slow and the hang is over. Not when one comes back with an error.
    void Answered(uint64_t number, int64_t nowNs, bool encoded)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        if (!calls_.erase(number))
        {
            const auto found = pictures_.find(number);
            if (found == pictures_.end())
            {
                return;
            }
            const bool oldest = found == pictures_.begin();
            pictures_.erase(found);
            if (oldest)
            {
                Restart(nowNs);
            }
        }
        if (hung_)
        {
            failed_ = failed_ || !encoded;
            if (pictures_.empty() && calls_.empty() && !failed_)
            {
                hung_ = false;
                over_ = true;
            }
        }
    }

    // From now on this process opens no session any more (MayOpenSession). A hang says it by itself.
    void OpenNoMore() { openNoMore_ = true; }
    bool OpensNoMore() const { return openNoMore_ || lateStop_; }
    // A late setup is still an answer. Refuse further opens locally, without a marker or exit hold.
    void SetupFinished(bool late)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!openNoMore_ && !lateStop_)
        {
            lateStop_ = late && previousLate_;
            previousLate_ = late;
        }
    }
    void EncodedPicture()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        previousLate_ = false;
    }
    bool LateStop() const { return lateStop_ && !openNoMore_; }
    // Only for a test program that has several hangs in one process.
    void ForgetForTesting()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        sealed_ = warned_ = false;
        previousLate_ = lateStop_ = false;
        openNoMore_ = false;
        place_ = 0;
        placeKept_ = false;
    }

    // Who has the one place for a hardware session (class Place). TakePlace: 0 when somebody has it.
    uint64_t TakePlace()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (sealed_ || place_ != 0)
        {
            return 0;
        }
        place_ = ++lastPlace_;
        return place_;
    }
    // True while number may give the place back: it has it, and nothing was left behind.
    bool MayFreePlace(uint64_t number)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return number != 0 && place_ == number && !placeKept_;
    }
    bool FreePlace(uint64_t number)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (number != 0 && place_ == number && !placeKept_)
        {
            place_ = 0;
            return true;
        }
        return false;
    }
    // Something was left behind: whoever has the place has it for good.
    void KeepPlace()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        placeKept_ = place_ != 0;
    }
    bool PlaceTaken()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return place_ != 0;
    }

    // Looks at the time. True when the encoder hangs.
    bool Hung(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        return hung_;
    }

    // True when it hangs or the oldest picture has waited for settings.lateNs.
    bool Late(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        return hung_ || (!pictures_.empty() && waitedNs_ >= settings_.lateNs) ||
               std::any_of(calls_.begin(), calls_.end(), [](const auto& entry) { return entry.second.late; });
    }

    // The helper process ended. If a picture was late then, the encoder may hang although nobody waits any more.
    void HelperEnded(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        if (!hung_ && !pictures_.empty() && waitedNs_ >= settings_.lateNs)
        {
            SetHung(nowNs);
            failed_ = true;
        }
    }

    // How long the end of the process should still wait. 0 when no picture is left in the encoder.
    int64_t HoldLeftNs(int64_t nowNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return hung_ && (!pictures_.empty() || !calls_.empty()) ? std::max<int64_t>(0, settings_.holdNs - (nowNs - hungAtNs_)) : 0;
    }

    // Observe all work, including answers published by calls admitted before Seal.
    bool Undecided(int64_t nowNs, bool includeLocal = true)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Look(nowNs);
        const bool pending = includeLocal ? !calls_.empty() :
            std::any_of(calls_.begin(), calls_.end(), [](const auto& entry) { return entry.second.running; });
        return !hung_ && (pending || (place_ != 0 && !pictures_.empty()));
    }
    bool Outstanding()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return !pictures_.empty() || !calls_.empty();
    }

    // What nobody has told yet, each once and the hang first: it is told also when it is over by then.
    Change TakeChange()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (std::exchange(hangToTell_, false))
        {
            return Change::Hung;
        }
        return std::exchange(over_, false) ? Change::Over : Change::None;
    }

private:
    void Restart(int64_t nowNs)
    {
        waitedNs_ = 0;
        lookedNs_ = nowNs;
    }

    void Look(int64_t nowNs)
    {
        if (slept_)
        {
            const int64_t slept = slept_();
            // The delta of the two raw clocks is stable while awake. Allow for sampling skew.
            if (lastSleep_ && slept - *lastSleep_ >= 1'000'000)
            {
                Restart(nowNs);
                for (auto& [id, call] : calls_)
                {
                    call.last = nowNs;
                    call.elapsed = call.total = 0;
                    call.late = false;
                }
            }
            lastSleep_ = std::max(lastSleep_.value_or(slept), slept);
        }
        for (auto& [id, call] : calls_)
        {
            if (!call.running)
            {
                continue;
            }
            const auto delta = std::clamp<int64_t>(nowNs - call.last, 0, settings_.maxStepNs);
            call.elapsed += delta;
            call.total += delta;
            call.last = std::max(call.last, nowNs);
            // Setup's late budget spans all driver work. A hang needs one unanswered operation.
            call.late |= call.total >= settings_.lateNs;
            if (!hung_ && call.elapsed >= settings_.hungNs)
            {
                SetHung(nowNs);
            }
        }
        if (pictures_.empty())
        {
            return;
        }
        waitedNs_ += std::clamp<int64_t>(nowNs - lookedNs_, 0, settings_.maxStepNs);
        lookedNs_ = std::max(lookedNs_, nowNs);
        if (!hung_ && waitedNs_ >= settings_.hungNs)
        {
            SetHung(nowNs);
        }
    }

    void SetHung(int64_t nowNs)
    {
        hung_ = true;
        openNoMore_ = true;
        failed_ = false;
        hungAtNs_ = nowNs;
        hangToTell_ = true;
        over_ = false;
    }

    struct Operation
    {
        int64_t last = 0;
        int64_t elapsed = 0;
        int64_t total = 0;
        bool running = false;
        bool late = false;
    };
    std::map<uint64_t, Operation> calls_;
    const Settings settings_;
    int64_t (*const slept_)();
    std::optional<int64_t> lastSleep_;
    std::mutex mutex_;
    std::set<uint64_t> pictures_; // the oldest first
    uint64_t last_ = 0;
    int64_t waitedNs_ = 0; // by the oldest one, in the time in which somebody looked
    int64_t lookedNs_ = 0;
    int64_t hungAtNs_ = 0;
    bool sealed_ = false;
    int64_t sealedAt_ = 0;
    bool warned_ = false;
    bool previousLate_ = false;
    std::atomic<bool> lateStop_{false};
    bool hung_ = false;
    bool failed_ = false;
    bool hangToTell_ = false;
    bool over_ = false;
    uint64_t place_ = 0; // who has it
    uint64_t lastPlace_ = 0;
    bool placeKept_ = false;
    std::atomic<bool> openNoMore_{false};
};

// Only for the log: does macOS give back the pictures that were in the encoder when the Mac went to sleep? Not known, and a lost
// one would look like a hang after waking. nowNs stands still while the Mac sleeps; sleptNs is how long it has slept in all.
class SleepLog
{
public:
    struct Line
    {
        size_t pictures = 0;
        size_t failed = 0; // of them came back without being encoded
        int64_t awakeMs = 0;
        bool back = false; // false: some are still out 2 s after waking
    };

    void Submitted(uint64_t number, int64_t nowNs, int64_t sleptNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        See(nowNs, sleptNs);
        in_.insert(number);
    }

    std::optional<Line> Answered(uint64_t number, int64_t nowNs, int64_t sleptNs, bool encoded)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        See(nowNs, sleptNs);
        in_.erase(number);
        if (waiting_.erase(number) == 0)
        {
            return std::nullopt;
        }
        line_.failed += encoded ? 0 : 1;
        if (!waiting_.empty())
        {
            return std::nullopt;
        }
        line_.awakeMs = (nowNs - wokeNs_) / 1'000'000;
        line_.back = true;
        return line_;
    }

    // Once after a sleep, when some are still out.
    std::optional<Line> Look(int64_t nowNs, int64_t sleptNs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        See(nowNs, sleptNs);
        if (waiting_.empty() || told_ || nowNs - wokeNs_ < 2'000'000'000)
        {
            return std::nullopt;
        }
        told_ = true;
        line_.awakeMs = (nowNs - wokeNs_) / 1'000'000;
        return line_;
    }

private:
    void See(int64_t nowNs, int64_t sleptNs)
    {
        if (sleptNs - sleptNs_ >= 1'000'000'000 && !in_.empty())
        {
            waiting_ = in_;
            line_ = {.pictures = in_.size()};
            wokeNs_ = nowNs;
            told_ = false;
        }
        sleptNs_ = sleptNs;
    }

    std::mutex mutex_;
    std::set<uint64_t> in_;
    std::set<uint64_t> waiting_; // of them, those from before the sleep
    Line line_;
    int64_t sleptNs_ = 0;
    int64_t wokeNs_ = 0;
    bool told_ = false;
};

// What the person reads, in the log and in the status file.
inline constexpr const char* kMessage =
    "The Mac's video encoder has stopped answering. Save your work, leave this application open for 4 minutes, then restart "
    "the Mac.";

// This process' watch. Never destroyed: callbacks may still come while the process ends.
Watch& ProcessWatch();
inline constexpr const char* kLateMessage =
    "The video encoder was late during two consecutive setups. Restart the application.";
inline const char* Refusal(const Watch& watch = ProcessWatch())
{
    return watch.LateStop() ? kLateMessage : kMessage;
}
// Test seams at the two OS boundaries. Throwing system_error exercises the actual rollback.
enum class Worker { Watcher, Close };
std::atomic<void (*)(Worker)>& LaunchHookForTesting();
std::atomic<uint64_t (*)(int)>& ClockHookForTesting();
// Arguments are evaluated before timing begins. Pause the caller for local processing
// when the driver delivers a callback on its own stack.
class Driver
{
public:
    Driver(Watch& watch, uint64_t number) : watch_(watch), number_(number) {}

    template<class Function, class... Args>
    decltype(auto) operator()(Function function, Args&&... args) const
    {
        Scope scope(*this);
        return function(std::forward<Args>(args)...);
    }

    class Callback
    {
    public:
        Callback() : caller_(std::exchange(current_, nullptr))
        {
            if (caller_) caller_->Timing(false);
        }
        ~Callback()
        {
            if (caller_) caller_->Timing(true);
            current_ = caller_;
        }
    private:
        const Driver* caller_;
    };

private:
    struct Scope
    {
        explicit Scope(const Driver& driver) : previous(std::exchange(current_, &driver))
        {
            driver.Timing(true, true);
        }
        ~Scope()
        {
            current_->Timing(false);
            current_ = previous;
        }
        const Driver* previous;
    };
    void Timing(bool running, bool start = false) const
    {
        if (number_) watch_.Timing(number_, NowNs(), running, start);
    }
    inline static thread_local const Driver* current_ = nullptr;
    Watch& watch_;
    uint64_t number_;
};

// Separate from callback lifetime. A synchronous answer cannot retire its caller.
class Call
{
public:
    explicit Call(Watch& watch = ProcessWatch()) : watch_(watch), number_(watch.Admit(NowNs())) {}
    Call(const Call&) = delete;
    Call& operator=(const Call&) = delete;
    ~Call() { Finish(); }
    explicit operator bool() const { return number_ != 0; }
    Driver Device() const { return Driver(watch_, number_); }
    void Finish()
    {
        if (number_)
        {
            watch_.Answered(std::exchange(number_, 0), NowNs(), true);
        }
    }

private:
    Watch& watch_;
    uint64_t number_;
};

// How long the Mac has slept since its start.
int64_t SleptNs();
// Watch::Submitted and Watch::Answered of this process' watch, with the log line about a sleep.
uint64_t PictureIn();
// Only for tests: called at the start of PictureIn, when the picture is no longer to be stopped and nobody can see it yet.
std::atomic<void (*)()>& PictureInHookForTesting();
// Only for tests: called by the thread that closes a session, before it takes it; and before each question to the loader.
std::atomic<void (*)()>& ClosingHookForTesting();
std::atomic<void (*)()>& LoaderHookForTesting();
void PictureOut(uint64_t number, bool encoded);
// Another value after each start of the Mac; empty when macOS does not tell. Not the time of the start: that value moves when
// the clock is set.
std::string BootId();

// The marker file in directory: another process of this start of the Mac saw a hang. Without effect after a restart, when the
// file cannot be read, or when somebody deletes it. The runtime never takes it away, also when the pictures come back: the
// session that was left behind may still be open, and another process would open one beside it.
std::string MarkerPath(const std::string& directory);
bool MarkerCounts(const std::string& directory, const std::string& bootId);
// Written beside the old one and put in its place, so that nobody ever reads half of it.
void WriteMarker(const std::string& directory, const std::string& bootId);

// Watch::Hung, and when that is new: the marker and one error line. When it is over: one line. It does not keep the library in
// memory: the thread that looks calls this, and it must not wait for a loader that waits for its end. LeftBehind and
// HoldBeforeEnd do that.
bool Hung(Watch& watch, const std::string& directory, int64_t nowNs);
// False when a session must not be opened now: hung, a picture is late, or the marker counts. After a hang in this process, or
// after LeftBehind, never again true for this watch. It does not ask whether the place is taken: who has it asks this again.
bool MayOpenSession(Watch& watch, const std::string& directory, const std::string& bootId, int64_t nowNs);
// An encoder session that did not close stays open in memory: one log line, this library stays loaded for its callbacks, and
// this process opens no other session. Before its owner goes on.
void LeftBehind(Watch& watch);
// The last try of a destructor: whatever has not drained by now is left behind, hang or not.
std::atomic<bool>& LastTry();
// At exit wait up to four awake minutes for unresolved work, pinning code if work remains.
// A detected hardware hang still gets its own full hold from the time of detection.
void HoldBeforeEnd(Watch& watch);

// The one place for a session of the hardware encoder, with the thread that looks while it is taken. Any thread.
class Place
{
public:
    // mayOpen is asked when the place is had; look is called every interval until it is given back, and once more after that
    // thread has ended. look may take no lock of who gives back.
    Place(Watch& watch, std::function<bool()> mayOpen, std::function<void()> look,
          std::chrono::milliseconds interval = std::chrono::milliseconds(100), std::optional<std::string> directory = {})
        : watch_(watch), mayOpen_(std::move(mayOpen)), look_(std::move(look)), interval_(interval),
          directory_(std::move(directory))
    {
    }
    ~Place() { StopLooking(); }

    // 0: no session may be opened. Otherwise the number for GiveBack.
    uint64_t Take(const char** lockError = nullptr);
    // After the session is closed, or when none was made. The thread has ended before the place is free. Without effect with
    // another number and after LeftBehind: then the place stays taken and the thread goes on looking.
    void GiveBack(uint64_t number);
    // Pause before the join lock to exercise a competing return and immediate reuse.
    static std::atomic<void (*)(Place&, uint64_t)>& ReturnHookForTesting();
    // Ends the thread and waits for it: at the end of the process, before what it uses is destroyed.
    void StopLooking();
    void ResetForTesting();

private:
    void JoinLocked();
    void LookUntilStopped();
    const char* LockDevice();
    void Release(uint64_t number);

    Watch& watch_;
    const std::function<bool()> mayOpen_;
    const std::function<void()> look_;
    const std::chrono::milliseconds interval_;
    const std::optional<std::string> directory_; // absent only in isolated unit watches
    int device_ = -1;
    std::mutex threadMutex_; // starting and joining; the thread never takes it
    std::thread thread_;
    std::mutex stopMutex_; // not held while anybody joins or looks
    std::condition_variable stopChanged_;
    bool stop_ = false;
};

// Holds this process' place for one encoder.
class Reservation
{
public:
    Reservation() = default;
    Reservation(const Reservation&) = delete;
    Reservation& operator=(const Reservation&) = delete;
    ~Reservation() { GiveBack(); }

    bool Take();
    void GiveBack();
    // Per reservation, so a concurrent attempt cannot change another caller's status.
    const char* ErrorOr(const char* fallback) const
    {
        const char* error = lockError_.load();
        return error ? error : fallback;
    }

private:
    std::atomic<const char*> lockError_{nullptr};
    std::atomic<uint64_t> number_{0};
};

// For the end of the process, after HoldBeforeEnd: nothing of this file runs on a thread of its own any more.
void StopWatching();
// Only for a test program that has several hangs in one process.
void ForgetForTesting();

// The same for this process' watch and directory.
const std::string& MarkerDirectory();
bool Hangs();
bool IsLate();
bool MayOpenSession();

// Only the retrying owner waits. Shutdown itself must return immediately on
// contention, including when called back by the very worker being joined.
inline thread_local bool lifecycleBusy = false;
void PauseBeforeRetry();

// For destructors, which cannot be tried again: stops up to 8 times, because a picture that is late may take 2 s until it
// counts as a hang and its encoder is left behind. After that DrainOrLeave leaves behind what still has not drained, so that no
// encoder makes a destructor abort. False: it did not stop for another reason, and the time to hold is over.
template <class Stop>
bool TryToEnd(Stop&& stop, Watch& watch = ProcessWatch())
{
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        lifecycleBusy = false;
        if (stop())
        {
            return true;
        }
        if (lifecycleBusy)
        {
            PauseBeforeRetry();
        }
    }
    LastTry() = true;
    const bool stopped = stop();
    LastTry() = false;
    if (!stopped)
    {
        HoldBeforeEnd(watch);
    }
    return stopped;
}

// Closes the encoder in slot. True: slot is empty, because the encoder has drained, or because it hangs and was left behind:
// its session stays open and the object stays in memory on purpose. False: not drained yet, try again.
template <class Encoder>
bool DrainOrLeave(std::shared_ptr<Encoder>& slot, std::chrono::nanoseconds timeout, Watch& watch,
                  const std::string& directory)
{
    if (slot == nullptr || slot->Shutdown(timeout))
    {
        slot.reset();
        return true;
    }
    if (!Hung(watch, directory, NowNs()) && !LastTry())
    {
        return false;
    }
    LeftBehind(watch);
    slot->ReleaseFrameSources(); // the application may destroy its swapchains
    static_cast<void>(new std::shared_ptr<Encoder>(std::move(slot))); // never deleted
    slot.reset();
    return true;
}

template <class Encoder>
bool DrainOrLeave(std::shared_ptr<Encoder>& slot, std::chrono::nanoseconds timeout)
{
    return DrainOrLeave(slot, timeout, ProcessWatch(), MarkerDirectory());
}

// Every encoder of the runtime. If it does not close within 0.5 s after its last owner let go, it is left behind: a session can
// block while it closes when the hardware hangs, and the plain destructor would then end the application.
template <class Encoder>
std::shared_ptr<Encoder> MakeDroppable()
{
    return std::shared_ptr<Encoder>(new Encoder(), [](Encoder* encoder) {
        if (encoder->Shutdown(std::chrono::milliseconds(500)))
        {
            delete encoder;
            return;
        }
        LeftBehind(ProcessWatch());
        encoder->ReleaseFrameSources();
    });
}

// For a caller that would try to open a session with every picture. After a refusal or a failure it asks again only a second
// later, and it says so once.
class Retry
{
public:
    bool May(Watch& watch, const std::string& directory, const std::string& bootId, int64_t nowNs);
    bool May() { return May(ProcessWatch(), MarkerDirectory(), BootId(), NowNs()); }
    void Failed(int64_t nowNs = NowNs()) { notBeforeNs_ = nowNs + 1'000'000'000; }

private:
    int64_t notBeforeNs_ = 0;
    bool told_ = false;
};
} // namespace oxrsys::encoder_hang
