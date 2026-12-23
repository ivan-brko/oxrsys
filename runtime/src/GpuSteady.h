// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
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

// When it runs. Values of their own only in the tests.
struct Limits
{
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
    bool switchedOff = false; // the setting became false; the worker fills this in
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
    // it rests until it is true again. Start sets it to true.
    void SetWanted(bool wanted) { wanted_.store(wanted, std::memory_order_relaxed); }

    bool Running() const { return running_.load(std::memory_order_acquire); } // the thread
    bool Filling() const { return filling_.load(std::memory_order_acquire); } // commands
    Rest Resting() const { return resting_.load(std::memory_order_acquire); } // why not, None while Filling
    uint64_t Starts() const { return starts_.load(std::memory_order_acquire); }

private:
    void Loop();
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
    std::atomic<bool> wanted_{true};
    std::atomic<uint64_t> starts_{0};
    std::atomic<uint64_t> pictures_{0};
    std::atomic<uint32_t> refreshHz_{0};
};

} // namespace oxrsys::gpu_steady
