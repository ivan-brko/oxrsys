// SPDX-License-Identifier: MPL-2.0
//
// LAB ONLY. PRIVATE APPLE API.
//
// GPU queue priority for the lab options [streaming] gpu_priority_copy_queue and gpu_priority_app_queue. Public Metal
// has no priority for render or compute queues. On macOS 26 the private -[IOGPUMetalCommandQueue setGPUPriority:]
// (with getGPUPriority) exists: a new queue reads 1, the call accepts 0, 1 and 2, a lower value runs first, and
// WindowServer puts its own queues at 0. Any other value ABORTS THE PROCESS in the driver (validateGPUPriority, seen
// with 3 on an M3 Pro), so nothing here ever passes a value outside 0-2, and the config refuses one at load.
//
// Every call goes through respondsToSelector: and a type check of the method signature; where either fails the queue
// is left untouched and the result says so. The private API may change or vanish with any macOS update.
#pragma once

#include <cstdint>
#include <string>

namespace oxrsys::gpu_priority
{

// The config value that leaves a queue alone (the default).
constexpr int kOff = -1;
// The only values ever passed to setGPUPriority:. 3 aborts the process.
constexpr int kMinPriority = 0;
constexpr int kMaxPriority = 2;

// Whether a priority may be passed to setGPUPriority: (0, 1 or 2).
constexpr bool IsSettable(long long priority)
{
    return priority >= kMinPriority && priority <= kMaxPriority;
}

// Whether a config value is accepted: kOff or a settable priority.
constexpr bool IsAcceptedConfigValue(long long value)
{
    return value == kOff || IsSettable(value);
}

// The platforms the private API was probed on: an Apple M3-family GPU ("Apple M3", "Apple M3 Pro", ...) on macOS 26.
// Elsewhere nothing is set unless the lab option gpu_priority_any_gpu overrides it.
constexpr int kKnownMacOsMajor = 26;
bool IsKnownPlatform(const std::string& deviceName, int macOsMajor);

struct PlatformGate
{
    bool allowed = false;
    std::string deviceName; // -name of the MTLDevice, "" where unreadable
    int macOsMajor = 0;
};

// Whether priorities may be set on queues of `device` (an id<MTLDevice> passed as void*): IsKnownPlatform, or anyGpu.
PlatformGate CheckPlatform(void* device, int macOsMajor, bool anyGpu);
// NSProcessInfo's operatingSystemVersion.majorVersion.
int CurrentMacOsMajor();
// "LAB gpu_priority skipped queue=copy: device=\"...\" macos=NN is not Apple M3* on macOS 26 ..."
std::string DescribeSkip(const char* queueName, const PlatformGate& gate);

struct QueueResult
{
    // The queue has setGPUPriority: and getGPUPriority with integer types. False = nothing was called.
    bool supported = false;
    // setGPUPriority: was called and returned YES.
    bool applied = false;
    // getGPUPriority before and after; -1 where it was not read.
    long long before = -1;
    long long after = -1;
};

// Reads getGPUPriority of an Objective-C queue object (an id passed as void*). False (and out untouched) where the
// queue is null or does not have the getter.
bool ReadQueuePriority(void* queue, long long& out);

// Sets the queue's GPU priority to `priority`, after reading it. Does nothing (supported = false) where the queue is
// null or lacks the selectors, and nothing at all (supported as found, applied = false) where `priority` is not 0-2.
QueueResult ApplyToQueue(void* queue, int priority);

// The before/after line for the log, e.g. "LAB gpu_priority queue=copy requested=0 supported=1 applied=1 before=1
// after=0".
std::string DescribeQueueResult(const char* queueName, int requested, const QueueResult& result);

// Holds a priority set on a queue that is not ours (the app's XrGraphicsBindingMetalKHR.commandQueue): retains the
// queue while held, and on Restore() (or destruction) puts back the priority it read before, then releases it.
class BorrowedQueuePriority
{
public:
    BorrowedQueuePriority() = default;
    ~BorrowedQueuePriority();
    BorrowedQueuePriority(const BorrowedQueuePriority&) = delete;
    BorrowedQueuePriority& operator=(const BorrowedQueuePriority&) = delete;

    // Applies `priority` (see ApplyToQueue), but only where the original priority reads back as settable (0-2), so
    // that Restore can always put it back; otherwise nothing is called (supported, applied = false, before = the
    // original). The queue is held only where the call was applied.
    QueueResult Apply(void* queue, int priority);
    // Puts the original priority back and lets go of the queue. No-op where nothing is held. Logs a LAB line.
    void Restore();
    bool Holding() const { return queue_ != nullptr; }
    long long Original() const { return original_; }

private:
    void* queue_ = nullptr;
    long long original_ = -1;
};

// The process's Darwin role and GPU role, read without privileges where the OS allows it.
struct ProcessRole
{
    // getpriority(PRIO_DARWIN_ROLE = 6, 0): 0 default, 1 UI focal, 2 UI, 3 non-UI, 4 UI non-focal, 5 TAL launch,
    // 6 Darwin BG. -1 with roleErrno set where unreadable.
    int role = -1;
    int roleErrno = 0;
    // task_policy_get(TASK_CATEGORY_POLICY) task role (public mach API): -1 where unreadable.
    int taskRole = -1;
    int taskRoleKr = 0;
    // getpriority(PRIO_DARWIN_GPU = 5, 0): usually EPERM without an entitlement.
    int gpuRole = -1;
    int gpuRoleErrno = 0;
};

ProcessRole ReadProcessRole();
std::string DescribeProcessRole(const ProcessRole& role);

} // namespace oxrsys::gpu_priority
