// SPDX-License-Identifier: MPL-2.0
//
// LAB ONLY. PRIVATE APPLE API: -[IOGPUMetalCommandQueue setGPUPriority:] / getGPUPriority. See GpuPriority.h.

#include "GpuPriority.h"

#import <Foundation/Foundation.h>
#include <CoreFoundation/CoreFoundation.h>
#include <mach/mach.h>
#include <mach/task_policy.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <spdlog/spdlog.h>

#include <cerrno>
#include <cstring>
#include <sys/resource.h>

namespace oxrsys::gpu_priority
{
namespace
{

// Private selectors (IOGPUMetalCommandQueue). Built from strings so that no private header is needed.
SEL SetterSelector()
{
    return sel_registerName("setGPUPriority:");
}

SEL GetterSelector()
{
    return sel_registerName("getGPUPriority");
}

// The first character of an Objective-C type encoding, past qualifiers such as 'r' (const) or 'V' (oneway).
char BaseType(const char* encoding)
{
    if (encoding == nullptr)
    {
        return '\0';
    }
    while (*encoding == 'r' || *encoding == 'n' || *encoding == 'N' || *encoding == 'o' || *encoding == 'O' ||
           *encoding == 'R' || *encoding == 'V')
    {
        ++encoding;
    }
    return *encoding;
}

bool Is64BitInteger(char type)
{
    return type == 'q' || type == 'Q' || type == 'l' || type == 'L';
}

bool Is32BitInteger(char type)
{
    return type == 'i' || type == 'I';
}

// The getter: an integer return and no arguments. Returns the return type, or '\0' where it is missing or not so.
char GetterType(id queue)
{
    SEL getter = GetterSelector();
    if (queue == nil || ![queue respondsToSelector:getter])
    {
        return '\0';
    }
    NSMethodSignature* signature = [queue methodSignatureForSelector:getter];
    if (signature == nil || signature.numberOfArguments != 2)
    {
        return '\0';
    }
    const char type = BaseType(signature.methodReturnType);
    return (Is64BitInteger(type) || Is32BitInteger(type)) ? type : '\0';
}

// The setter: one integer argument; returns BOOL or nothing. Returns the return type ('B', 'c' or 'v'), or '\0'.
char SetterReturnType(id queue)
{
    SEL setter = SetterSelector();
    if (queue == nil || ![queue respondsToSelector:setter])
    {
        return '\0';
    }
    NSMethodSignature* signature = [queue methodSignatureForSelector:setter];
    if (signature == nil || signature.numberOfArguments != 3)
    {
        return '\0';
    }
    const char argument = BaseType([signature getArgumentTypeAtIndex:2]);
    if (!Is64BitInteger(argument) && !Is32BitInteger(argument))
    {
        return '\0';
    }
    const char result = BaseType(signature.methodReturnType);
    return (result == 'B' || result == 'c' || result == 'v') ? result : '\0';
}

long long CallGetter(id queue, char type)
{
    if (Is32BitInteger(type))
    {
        return static_cast<long long>(((int (*)(id, SEL))objc_msgSend)(queue, GetterSelector()));
    }
    return static_cast<long long>(((long long (*)(id, SEL))objc_msgSend)(queue, GetterSelector()));
}

// Only ever called with 0-2 (callers check IsSettable first).
bool CallSetter(id queue, char returnType, int priority)
{
    const unsigned long long value = static_cast<unsigned long long>(priority);
    if (returnType == 'v')
    {
        ((void (*)(id, SEL, unsigned long long))objc_msgSend)(queue, SetterSelector(), value);
        return true;
    }
    return ((BOOL (*)(id, SEL, unsigned long long))objc_msgSend)(queue, SetterSelector(), value) ? true : false;
}

} // namespace

bool ReadQueuePriority(void* queue, long long& out)
{
    @autoreleasepool
    {
        id object = (__bridge id)queue;
        const char type = GetterType(object);
        if (type == '\0')
        {
            return false;
        }
        out = CallGetter(object, type);
        return true;
    }
}

QueueResult ApplyToQueue(void* queue, int priority)
{
    QueueResult result;
    @autoreleasepool
    {
        id object = (__bridge id)queue;
        const char getterType = GetterType(object);
        const char setterReturn = SetterReturnType(object);
        if (getterType == '\0' || setterReturn == '\0')
        {
            return result;
        }
        result.supported = true;
        result.before = CallGetter(object, getterType);
        // The guard that keeps the process alive: the driver aborts on anything but 0-2.
        if (!IsSettable(priority))
        {
            result.after = result.before;
            return result;
        }
        result.applied = CallSetter(object, setterReturn, priority);
        result.after = CallGetter(object, getterType);
    }
    return result;
}

std::string DescribeQueueResult(const char* queueName, int requested, const QueueResult& result)
{
    return fmt::format("LAB gpu_priority queue={} requested={} supported={} applied={} before={} after={} "
                       "(private API setGPUPriority:)",
                       queueName, requested, result.supported ? 1 : 0, result.applied ? 1 : 0, result.before,
                       result.after);
}

BorrowedQueuePriority::~BorrowedQueuePriority()
{
    Restore();
}

QueueResult BorrowedQueuePriority::Apply(void* queue, int priority)
{
    Restore();
    long long original = -1;
    if (ReadQueuePriority(queue, original) && !IsSettable(original))
    {
        // Not ours, and its priority could not be put back: leave it alone.
        QueueResult untouched;
        untouched.supported = true;
        untouched.before = original;
        untouched.after = original;
        return untouched;
    }
    QueueResult result = ApplyToQueue(queue, priority);
    if (result.applied && IsSettable(result.before))
    {
        CFRetain(queue);
        queue_ = queue;
        original_ = result.before;
    }
    return result;
}

void BorrowedQueuePriority::Restore()
{
    if (queue_ == nullptr)
    {
        return;
    }
    void* queue = queue_;
    queue_ = nullptr;
    const QueueResult result = ApplyToQueue(queue, static_cast<int>(original_));
    spdlog::info("LAB gpu_priority restored queue=app original={} supported={} applied={} before={} after={}",
                 original_, result.supported ? 1 : 0, result.applied ? 1 : 0, result.before, result.after);
    CFRelease(queue);
    original_ = -1;
}

bool IsKnownPlatform(const std::string& deviceName, int macOsMajor)
{
    if (macOsMajor != kKnownMacOsMajor)
    {
        return false;
    }
    // "Apple M3", "Apple M3 Pro", "Apple M3 Max", "Apple M3 Ultra"; not "Apple M30" should one ever exist.
    static const std::string kPrefix = "Apple M3";
    if (deviceName.compare(0, kPrefix.size(), kPrefix) != 0)
    {
        return false;
    }
    return deviceName.size() == kPrefix.size() || deviceName[kPrefix.size()] == ' ';
}

PlatformGate CheckPlatform(void* device, int macOsMajor, bool anyGpu)
{
    PlatformGate gate;
    gate.macOsMajor = macOsMajor;
    @autoreleasepool
    {
        id object = (__bridge id)device;
        if (object != nil && [object respondsToSelector:@selector(name)])
        {
            id name = ((id (*)(id, SEL))objc_msgSend)(object, @selector(name));
            if ([name isKindOfClass:[NSString class]])
            {
                gate.deviceName = [(NSString*)name UTF8String] ?: "";
            }
        }
    }
    gate.allowed = anyGpu || IsKnownPlatform(gate.deviceName, macOsMajor);
    return gate;
}

int CurrentMacOsMajor()
{
    return static_cast<int>([[NSProcessInfo processInfo] operatingSystemVersion].majorVersion);
}

std::string DescribeSkip(const char* queueName, const PlatformGate& gate)
{
    return fmt::format("LAB gpu_priority skipped queue={}: device=\"{}\" macos={} is not Apple M3* on macOS {} "
                       "(set gpu_priority_any_gpu = true to apply anyway; private API)",
                       queueName, gate.deviceName, gate.macOsMajor, kKnownMacOsMajor);
}

ProcessRole ReadProcessRole()
{
    ProcessRole role;
    // PRIO_DARWIN_ROLE (6) and PRIO_DARWIN_GPU (5) are private values (XNU bsd/sys/resource_private.h) passed to the
    // public getpriority. Reading the own role needs no privilege; the GPU role usually returns EPERM.
    errno = 0;
    const int darwinRole = getpriority(6, 0);
    role.roleErrno = errno;
    role.role = role.roleErrno == 0 ? darwinRole : -1;

    errno = 0;
    const int gpuRole = getpriority(5, 0);
    role.gpuRoleErrno = errno;
    role.gpuRole = role.gpuRoleErrno == 0 ? gpuRole : -1;

    task_category_policy_data_t category = {};
    mach_msg_type_number_t count = TASK_CATEGORY_POLICY_COUNT;
    boolean_t getDefault = FALSE;
    const kern_return_t kr = task_policy_get(mach_task_self(), TASK_CATEGORY_POLICY,
                                             reinterpret_cast<task_policy_t>(&category), &count, &getDefault);
    role.taskRoleKr = kr;
    role.taskRole = kr == KERN_SUCCESS ? static_cast<int>(category.role) : -1;
    return role;
}

std::string DescribeProcessRole(const ProcessRole& role)
{
    static const char* const kRoleNames[] = {"default", "ui_focal", "ui", "non_ui", "ui_non_focal", "tal_launch",
                                              "darwin_bg"};
    const char* roleName = (role.role >= 0 && role.role < 7) ? kRoleNames[role.role] : "?";
    return fmt::format("LAB process_role darwin_role={}({}) darwin_role_err={} task_role={} task_role_kr={} "
                       "gpu_role={} gpu_role_err={}",
                       role.role, roleName, role.roleErrno == 0 ? "0" : std::strerror(role.roleErrno), role.taskRole,
                       role.taskRoleKr, role.gpuRole, role.gpuRoleErrno == 0 ? "0" : std::strerror(role.gpuRoleErrno));
}

} // namespace oxrsys::gpu_priority
