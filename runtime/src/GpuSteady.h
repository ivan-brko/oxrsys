// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

// keep_gpu_steady: a small filler for the Mac's graphics chip while pictures are being sent.
//
// Between two pictures the chip has nothing to do, and macOS lowers its clock and raises it again many times a second.
// The copy, the encoder's input and the application's next picture then take now 1 ms, now 3, and some pictures miss
// their refresh. With one very small command after the other the chip is never idle and the clock stays where it is.
//
// Where: in the runtime, so inside the application's process. The encoder helper is no place for it: a Mac application
// for Apple silicon encodes in its own process and has no helper. And a filler in this process cannot stay behind: when
// the application ends, crashes or is killed, the kernel takes its threads and its Metal queue away.
//
// When: from the first picture sent until none has been sent for half a second (the headset sleeps or is gone, the
// application hangs or loads), and at the latest when the stream stops. Not while macOS reports serious heat, not on
// battery, not in Low Power Mode, not while the setting is false in the settings file (read again while it runs), and
// not while the application misses its rate: a full chip needs no filler, and the application needs all of it. It
// does not get smaller instead: one thread group is the least there is, and shorter commands or gaps between them
// would only let the clock fall again. For the rest of the session (until the next StreamingServer::Start) it stays
// off after the second serious heat that began while it ran and after the first critical one, after the third full
// chip, after keep_gpu_steady_minutes of running, when the battery loses charge although a charger is connected, and
// after a failed command.
//
// What the rule about the rate does NOT see: pictures that are sent but come too late for their refresh. The
// application can deliver 90 pictures a second while the headset repeats one in ten. The rule is a brake for a full
// chip, no proof that the filler does no harm; that takes a comparison with and without it.
//
// keep_gpu_steady = auto: the filler costs about 8 to 10 W, and many scenes do not need it. macOS then lets the chip
// settle at one clock by itself, and the encoder's copies all take about the same time. In other scenes the clock goes
// up and down all the time, and the slow copies take much longer than the average. SwingRule below looks at that once a
// second and, when it holds, wants the filler from then on, until the session ends. It is one way on purpose: with the
// filler the copies are even, so that nothing would show whether it is still needed. Every brake above stays above it.
//
// Public Metal API only. Metal has no public way to give a queue a lower priority, so the size below keeps the filler
// out of the way: one thread group occupies one core of the chip (of 14 or 18 in an M3 Pro), for about 0.3 ms.
//
// The end: Stop returns when every command has come back from the chip, or after Limits::endTimeout. A command that
// comes back later than that finds everything it touches: its completion handler owns its state, the chip object is
// left alone instead of destroyed, and the library stays in memory from before the first command (KeepLibraryLoaded).
// So Stop need not fail as it does for the encoder, whose late callbacks reach into the server. Two waits have no
// limit of their own, both on macOS: compiling the small program after the first picture, as the encoder does with
// its own, and the question for the power source once a second.
namespace oxrsys::gpu_steady
{

using Clock = std::chrono::steady_clock;

// The size of the filler. All of it is here, because the comparison of the Mac's power draw may change it.
struct Load
{
    uint32_t threadsPerGroup = 32; // one SIMD group
    uint32_t groups = 1;           // each may occupy one more core
    uint32_t loops = 20'000;       // multiply-adds per thread: about 0.31 ms a command at the full clock (M3 Pro)
    uint32_t inFlight = 2;         // commands submitted and not finished; with 1 there is a gap after each
};
inline constexpr Load kLoad{};

// keep_gpu_steady = auto. One second of the stream as the log line "encode queue ... gpu(average/p95)" shows it.
struct CopySecond
{
    double averageMs = 0.0; // the encoder's copy of a picture, from its start until the graphics chip has done it
    double p95Ms = 0.0;
    size_t pictures = 0;                 // that the two figures come from
    std::chrono::duration<double> length{0.0}; // since the second before
    uint32_t repeats = 0;                // refreshes the headset had to repeat; for the log only, never for the rule
};

// Does the chip's clock go up and down? 1.25 and "4 of 5" were chosen on 23 December 2026 on 39 recorded runs on one
// Mac (M3 Pro), the same ones that TestGpuSteady.cpp feeds in, and are fixed since then: new runs may show that
// they are wrong, but they are not to be moved until the new runs fit.
class SwingRule
{
public:
    static constexpr double kRatio = 1.25; // p95 over average, more than this: the second swings
    static constexpr int kNeeded = 4;      // so many seconds that swing ...
    static constexpr size_t kOf = 5;       // ... of the last so many
    // Not judged, neither way: the first seconds of a stream and those after a gap (pictures come slowly, and the
    // application still loads). A second that took longer than kLongest is a gap; it also makes the rule start again.
    static constexpr std::chrono::duration<double> kStart{3.0};
    static constexpr std::chrono::duration<double> kLongest{1.5};
    // Of fewer pictures the p95 is one of the two slowest: chance. Such a second counts as one that does not swing.
    static constexpr size_t kFewest = 45;

    // True once: with the second that decides it.
    bool Step(const CopySecond& second);
    bool Fired() const { return fired_; }
    static double Ratio(const CopySecond& second);
    static bool Swings(const CopySecond& second);
    // The last kOf seconds that were judged, the oldest first.
    const std::deque<CopySecond>& Last() const { return last_; }
    uint64_t Judged() const { return judged_; }
    uint64_t Swung() const { return swung_; }

private:
    std::deque<CopySecond> last_;
    std::chrono::duration<double> streamed_{0.0}; // since the start or the last gap
    bool started_ = false;
    bool fired_ = false;
    uint64_t judged_ = 0;
    uint64_t swung_ = 0;
};

// What switching the filler on in the middle of a stream did to the pictures: the longest time that one needed on the
// Mac, and the longest time between two, in the two seconds before and after. For the log.
class SwitchOnReport
{
public:
    static constexpr std::chrono::seconds kAround{2};
    struct Side
    {
        size_t pictures = 0;
        double longestMs = 0.0;
        double longestGapMs = 0.0;
    };
    struct Report
    {
        Side before;
        Side after; // its first gap is the one in which the filler was switched on
    };
    void OnPicture(Clock::time_point now, double tookMs);
    void OnSwitch(Clock::time_point now); // only the first one counts
    // Once: when two seconds have passed since the switch, or with what there is when the stream ends.
    std::optional<Report> Take(Clock::time_point now, bool ends = false);

private:
    struct Picture
    {
        Clock::time_point at;
        double tookMs;
    };
    std::deque<Picture> pictures_; // the last two seconds; from the switch on all until the report
    std::optional<Clock::time_point> switch_;
    bool done_ = false;
};

// When it runs. Values of their own only in the tests.
struct Limits
{
    bool automatic = false;                           // keep_gpu_steady = auto, as the session starts
    // With auto it starts in the middle of a stream: for so long with pauses between the commands, that get shorter.
    std::chrono::milliseconds rampFor{1'000};
    std::chrono::microseconds rampPause{3'000};       // the first one
    std::chrono::milliseconds silence{500};           // no picture for so long: the stream rests
    std::chrono::milliseconds conditionsEvery{1'000}; // heat and power are read this often
    int heatAtMost = 2;                               // the second serious heat while it ran: off for the session
    std::chrono::milliseconds coolFor{60'000};        // after serious heat: only when it has been cooler for so long
    std::chrono::milliseconds grace{3'000};           // the first pictures of a stream may come slowly
    std::chrono::milliseconds rateWindow{1'000};
    int lowWindows = 2;                               // so many windows in a row ...
    double lowShare = 0.9;                            // ... with less than this share of the refreshes: chip full
    std::chrono::milliseconds firstPause{10'000};     // then at least this long without, the next time twice as long
    int fullChipAtMost = 3;                           // the third time in a session: off for the rest of it
    std::chrono::milliseconds runAtMost{120 * 60'000}; // keep_gpu_steady_minutes; only the time in which it runs counts
    int chargeLost = 3;                               // percent under the highest charge with this charger: too weak
    int chargeLow = 30;                               // or under this many percent and not charging ...
    std::chrono::milliseconds chargeLowFor{60'000};   // ... for so long (a charger just connected needs a moment)
    std::chrono::milliseconds commandTimeout{250};    // wait at most this long for a command to finish
    std::chrono::milliseconds endTimeout{1'000};      // ... and at the end of the stream for the last ones
    std::chrono::milliseconds restPoll{50};           // while it rests the thread looks this often
    std::chrono::milliseconds logEvery{10'000};
};

struct Conditions
{
    enum class Heat
    {
        Nominal,
        Fair,
        Serious,
        Critical
    };
    Heat heat = Heat::Nominal;
    bool onBattery = false;
    bool lowPowerMode = false;
    bool hasBattery = false;
    int chargePercent = 100;  // with hasBattery
    bool charging = false;    // with hasBattery
    // The worker fills these in:
    bool switchedOff = false; // the setting became false
    bool notNeeded = false;   // the setting is auto, and SwingRule has not fired
};

// NSProcessInfoThermalState, as the number macOS gives.
Conditions::Heat HeatFromThermalState(long state);

// What macOS says about its power sources, as it was read.
struct PowerReading
{
    std::string providing; // IOPSGetProvidingPowerSourceType; empty: not known
    bool battery = false;  // an internal battery is there
    int current = 0;       // its charge, in the unit of max
    int max = 0;
    bool charging = false;
};
// Fills in the four fields about power.
void SetPower(Conditions& conditions, const PowerReading& reading);

// Why the filler rests; None = it runs.
enum class Rest
{
    None,
    SwitchedOff,
    NotNeeded,
    NoPictures,
    Heat,
    Battery,
    LowPowerMode,
    ChipFull,
    // For the rest of the session:
    HeatAgain,
    ChipFullAgain,
    TimeOver,
    WeakCharger,
    CommandFailed,
    StreamEnded
};
const char* Describe(Rest rest);

// Decides whether the filler runs. No thread, no clock and no chip of its own.
class Policy
{
public:
    explicit Policy(const Limits& limits = {}) : limits_(limits) {}

    // pictures: sent since the start, only growing. refreshHz: what the headset shows; 0 = not known.
    Rest Step(Clock::time_point now, uint64_t pictures, uint32_t refreshHz, const Conditions& conditions);
    // A command did not finish in time: the chip has more to do than it can.
    void OnCommandLate(Clock::time_point now) { Pause(now); }
    // A command failed: no more for this session. It shares the application's process, and Metal may count the fault
    // against the whole process.
    void OnCommandFailed() { End(Rest::CommandFailed); }

private:
    void Pause(Clock::time_point now);
    void WatchCharge(Clock::time_point now, const Conditions& conditions);
    // Off for the rest of the session; the first reason stays.
    void End(Rest reason) { ended_ = ended_ == Rest::None ? reason : ended_; }

    Limits limits_;
    Rest ended_ = Rest::None;
    bool running_ = false;
    Clock::time_point lastStep_{};
    Clock::duration ran_{0};

    bool streaming_ = false;
    uint64_t pictures_ = 0;
    Clock::time_point lastPicture_{};
    Clock::time_point streamStart_{};

    bool hot_ = false;
    int heats_ = 0; // that began while it ran, in this session
    std::optional<Clock::time_point> coolerSince_;

    Clock::time_point windowStart_{};
    uint64_t windowPictures_ = 0;
    int lowWindows_ = 0;
    bool lastWindowGood_ = false;
    bool chipFull_ = false;
    int fullChips_ = 0; // in this session
    Clock::time_point pauseEnd_{};

    int highestCharge_ = 0; // since the charger was connected
    std::optional<Clock::time_point> chargeLowSince_;
};

// What the filler needs from the graphics chip. Only the worker's thread calls it.
class Chip
{
public:
    enum class Result
    {
        Submitted,
        Late, // no command finished within the timeout; nothing was submitted
        Failed
    };
    struct Totals
    {
        uint64_t commands = 0;
        double commandSeconds = 0.0; // the sum of the commands' own times
        double coveredSeconds = 0.0; // the time in which at least one of them ran
    };
    virtual ~Chip() = default;
    virtual bool Prepare(std::string& error) = 0;
    // Waits until there is room for one more command, then submits it.
    virtual Result Submit(std::chrono::milliseconds timeout) = 0;
    // Waits until none is left. False when some still run after the timeout.
    virtual bool Drain(std::chrono::milliseconds timeout) = 0;
    // Since the last call.
    virtual Totals TakeTotals() = 0;
};

using ReadConditions = std::function<Conditions()>;

// The Mac's chip, and its heat and power (GpuSteadyMetal.mm).
std::unique_ptr<Chip> MakeMetalChip(const Load& load = kLoad);
Conditions ReadMacConditions();

// Keeps the library with this address in memory until the process ends, whoever unloads it: macOS calls a command's
// completion handler on a thread of its own, and Stop cannot see when that thread has left the handler's last line.
// False when the address belongs to no library, or macOS refuses.
bool KeepLibraryLoaded(const void* address);

class Worker
{
public:
    Worker() = default;
    ~Worker() { Stop(); }
    Worker(const Worker&) = delete;
    Worker& operator=(const Worker&) = delete;

    // Starts the thread. The chip is not touched before the first picture. False when it already runs.
    bool Start(std::unique_ptr<Chip> chip, ReadConditions readConditions, const Limits& limits = {});
    // Ends the thread and waits for the commands in flight. False when some had not come back after
    // Limits::endTimeout: the worker is done with them all the same (see the end, above), and says so in the log.
    // Safe at any time and again.
    bool Stop();

    // For the thread that sends the pictures: after each one that was sent. No lock, never waits.
    void OnPicture(uint32_t refreshHz)
    {
        refreshHz_.store(refreshHz, std::memory_order_relaxed);
        pictures_.fetch_add(1, std::memory_order_relaxed);
    }

    // keep_gpu_steady as the settings file has it now; for the thread that reads the settings for every picture. False:
    // it rests until it is true again. Automatic (with wanted): it rests until SwingRule has fired in this session.
    // Start sets it to true, or to auto with Limits::automatic.
    void SetWanted(bool wanted, bool automatic = false)
    {
        wanted_.store(!wanted ? Wanted::No : automatic ? Wanted::Auto : Wanted::Yes, std::memory_order_relaxed);
    }

    // For auto; without it both do nothing. Once a second, and for every picture when it is encoded (the time it took on
    // the Mac). From any thread; a short lock that is never held while something waits for the chip.
    void OnSecond(const CopySecond& second);
    void OnEncoded(double tookMs);

    bool Running() const { return running_.load(std::memory_order_acquire); } // the thread
    bool Filling() const { return filling_.load(std::memory_order_acquire); } // commands
    Rest Resting() const { return resting_.load(std::memory_order_acquire); } // why not, None while Filling
    bool Swung() const { return swung_.load(std::memory_order_acquire); }     // auto: the rule has fired
    uint64_t Starts() const { return starts_.load(std::memory_order_acquire); }

private:
    enum class Wanted : uint8_t
    {
        No,
        Yes,
        Auto
    };
    void Loop();
    void LogSwitchOn(const std::optional<SwitchOnReport::Report>& report);
    void LogShare(const char* what, std::chrono::duration<double> time);

    std::mutex lifecycle_; // one Start or Stop at a time
    std::mutex mutex_;
    std::condition_variable wake_;
    bool stopRequested_ = false;
    std::thread thread_;
    std::unique_ptr<Chip> chip_;
    ReadConditions readConditions_;
    Limits limits_;
    bool allBack_ = true; // written by the thread, read after its end
    std::atomic<bool> running_{false};
    std::atomic<bool> filling_{false};
    std::atomic<Rest> resting_{Rest::NoPictures};
    std::atomic<Wanted> wanted_{Wanted::Yes};
    std::atomic<bool> swung_{false};
    std::mutex autoMutex_; // the next two; never taken together with mutex_
    SwingRule rule_;
    SwitchOnReport switchOn_;
    std::atomic<uint64_t> starts_{0};
    std::atomic<uint64_t> pictures_{0};
    std::atomic<uint32_t> refreshHz_{0};
};

} // namespace oxrsys::gpu_steady
