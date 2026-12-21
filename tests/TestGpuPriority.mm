// SPDX-License-Identifier: MPL-2.0
//
// gpu_priority (lab, private API): the guards around -[IOGPUMetalCommandQueue setGPUPriority:], against fake queue
// objects only. No Metal device or queue is made, so nothing here touches the GPU.

#import <Foundation/Foundation.h>
#include <catch2/catch_test_macros.hpp>
#include "GpuPriority.h"

#include <string>
#include <vector>

namespace gp = oxrsys::gpu_priority;

// Like IOGPUMetalCommandQueue: BOOL setGPUPriority:(NSUInteger), NSUInteger getGPUPriority, a new queue at 1. Records
// every set; a value the driver would abort on is recorded in `invalidSets` instead of being applied.
@interface OxrFakeGpuQueue : NSObject
{
@public
    NSUInteger priority;
    std::vector<unsigned long long> sets;
    int invalidSets;
    BOOL refuse;
}
- (BOOL)setGPUPriority:(NSUInteger)value;
- (NSUInteger)getGPUPriority;
@end

@implementation OxrFakeGpuQueue
- (instancetype)init
{
    if ((self = [super init]))
    {
        priority = 1;
        invalidSets = 0;
        refuse = NO;
    }
    return self;
}
- (BOOL)setGPUPriority:(NSUInteger)value
{
    sets.push_back(value);
    if (value > 2)
    {
        ++invalidSets; // the real driver aborts the process here
        return NO;
    }
    if (refuse)
    {
        return NO;
    }
    priority = value;
    return YES;
}
- (NSUInteger)getGPUPriority
{
    return priority;
}
@end

// A queue on an OS without the private API: neither selector.
@interface OxrFakeQueueWithoutPriority : NSObject
@end
@implementation OxrFakeQueueWithoutPriority
@end

// Only the setter: nothing may be called, since the priority to restore could not be read.
@interface OxrFakeQueueSetterOnly : NSObject
{
@public
    int setCalls;
}
- (BOOL)setGPUPriority:(NSUInteger)value;
@end
@implementation OxrFakeQueueSetterOnly
- (BOOL)setGPUPriority:(NSUInteger)value
{
    (void)value;
    ++setCalls;
    return YES;
}
@end

// Same selector names, other types (an object getter, a float setter): treated as missing.
@interface OxrFakeQueueOtherTypes : NSObject
{
@public
    int setCalls;
}
- (void)setGPUPriority:(float)value;
- (id)getGPUPriority;
@end
@implementation OxrFakeQueueOtherTypes
- (void)setGPUPriority:(float)value
{
    (void)value;
    ++setCalls;
}
- (id)getGPUPriority
{
    return nil;
}
@end

// A getter that reports a value outside 0-2 (as if the OS changed the scale): the app's queue is then left alone.
@interface OxrFakeQueueOddOriginal : OxrFakeGpuQueue
@end
@implementation OxrFakeQueueOddOriginal
- (instancetype)init
{
    if ((self = [super init]))
    {
        priority = 7;
    }
    return self;
}
@end

// A device with -name, like id<MTLDevice>.
@interface OxrFakeDevice : NSObject
{
@public
    NSString* deviceName;
}
- (NSString*)name;
@end
@implementation OxrFakeDevice
- (NSString*)name
{
    return deviceName;
}
@end

TEST_CASE("gpu_priority applies only on an Apple M3-family GPU on macOS 26 unless any_gpu", "[gpupriority]")
{
    STATIC_REQUIRE(gp::kKnownMacOsMajor == 26);
    for (const char* known : {"Apple M3", "Apple M3 Pro", "Apple M3 Max", "Apple M3 Ultra"})
    {
        CAPTURE(known);
        CHECK(gp::IsKnownPlatform(known, 26));
        CHECK_FALSE(gp::IsKnownPlatform(known, 25));
        CHECK_FALSE(gp::IsKnownPlatform(known, 27));
    }
    for (const char* other : {"Apple M1", "Apple M2 Pro", "Apple M4 Max", "Apple M30", "Apple M3Pro", "apple m3",
                              "AMD Radeon Pro 5500M", "Intel(R) UHD Graphics 630", "", " Apple M3"})
    {
        CAPTURE(other);
        CHECK_FALSE(gp::IsKnownPlatform(other, 26));
    }

    @autoreleasepool
    {
        OxrFakeDevice* m3 = [[OxrFakeDevice alloc] init];
        m3->deviceName = @"Apple M3 Pro";
        OxrFakeDevice* m4 = [[OxrFakeDevice alloc] init];
        m4->deviceName = @"Apple M4";
        OxrFakeQueueWithoutPriority* nameless = [[OxrFakeQueueWithoutPriority alloc] init];

        gp::PlatformGate gate = gp::CheckPlatform((void*)m3, 26, false);
        CHECK(gate.allowed);
        CHECK(gate.deviceName == "Apple M3 Pro");
        CHECK(gate.macOsMajor == 26);
        CHECK_FALSE(gp::CheckPlatform((void*)m3, 27, false).allowed);
        CHECK_FALSE(gp::CheckPlatform((void*)m4, 26, false).allowed);
        CHECK_FALSE(gp::CheckPlatform((void*)nameless, 26, false).allowed);
        CHECK_FALSE(gp::CheckPlatform(nullptr, 26, false).allowed);
        // gpu_priority_any_gpu overrides the gate.
        CHECK(gp::CheckPlatform((void*)m4, 26, true).allowed);
        CHECK(gp::CheckPlatform((void*)m3, 27, true).allowed);
        CHECK(gp::CheckPlatform(nullptr, 15, true).allowed);

        gate = gp::CheckPlatform((void*)m4, 26, false);
        CHECK(gp::DescribeSkip("copy", gate) ==
              "LAB gpu_priority skipped queue=copy: device=\"Apple M4\" macos=26 is not Apple M3* on macOS 26 "
              "(set gpu_priority_any_gpu = true to apply anyway; private API)");
        CHECK(gp::CurrentMacOsMajor() >= 14);

        [m3 release];
        [m4 release];
        [nameless release];
    }
}

TEST_CASE("gpu_priority settable values are 0-2 only; config accepts -1 too", "[gpupriority]")
{
    STATIC_REQUIRE(gp::kOff == -1);
    STATIC_REQUIRE(gp::IsSettable(0));
    STATIC_REQUIRE(gp::IsSettable(1));
    STATIC_REQUIRE(gp::IsSettable(2));
    STATIC_REQUIRE_FALSE(gp::IsSettable(3));
    STATIC_REQUIRE_FALSE(gp::IsSettable(-1));
    STATIC_REQUIRE_FALSE(gp::IsSettable(255));
    STATIC_REQUIRE(gp::IsAcceptedConfigValue(-1));
    STATIC_REQUIRE(gp::IsAcceptedConfigValue(0));
    STATIC_REQUIRE(gp::IsAcceptedConfigValue(2));
    STATIC_REQUIRE_FALSE(gp::IsAcceptedConfigValue(3));
    STATIC_REQUIRE_FALSE(gp::IsAcceptedConfigValue(-2));
}

TEST_CASE("gpu_priority sets a queue that has the private API and reads it back", "[gpupriority]")
{
    @autoreleasepool
    {
        OxrFakeGpuQueue* queue = [[OxrFakeGpuQueue alloc] init];
        for (int priority : {0, 2, 1})
        {
            const gp::QueueResult result = gp::ApplyToQueue((void*)queue, priority);
            CHECK(result.supported);
            CHECK(result.applied);
            CHECK(result.after == priority);
            CHECK(queue->priority == static_cast<NSUInteger>(priority));
        }
        CHECK(queue->sets == std::vector<unsigned long long>{0, 2, 1});

        long long read = -5;
        REQUIRE(gp::ReadQueuePriority((void*)queue, read));
        CHECK(read == 1);

        const gp::QueueResult first = gp::ApplyToQueue((void*)queue, 0);
        CHECK(first.before == 1);
        CHECK(first.after == 0);
        CHECK(gp::DescribeQueueResult("copy", 0, first) ==
              "LAB gpu_priority queue=copy requested=0 supported=1 applied=1 before=1 after=0 "
              "(private API setGPUPriority:)");
        [queue release];
    }
}

TEST_CASE("gpu_priority never passes a value outside 0-2 to the queue", "[gpupriority]")
{
    @autoreleasepool
    {
        OxrFakeGpuQueue* queue = [[OxrFakeGpuQueue alloc] init];
        for (int priority : {3, 4, -1, -2, 255, 1 << 30})
        {
            const gp::QueueResult result = gp::ApplyToQueue((void*)queue, priority);
            CHECK(result.supported);
            CHECK_FALSE(result.applied);
            CHECK(result.before == 1);
            CHECK(result.after == 1);
        }
        CHECK(queue->sets.empty());
        CHECK(queue->invalidSets == 0);
        CHECK(queue->priority == 1);
        [queue release];
    }
}

TEST_CASE("gpu_priority is a no-op on a queue without the private selectors", "[gpupriority]")
{
    @autoreleasepool
    {
        OxrFakeQueueWithoutPriority* plain = [[OxrFakeQueueWithoutPriority alloc] init];
        gp::QueueResult result = gp::ApplyToQueue((void*)plain, 0);
        CHECK_FALSE(result.supported);
        CHECK_FALSE(result.applied);
        CHECK(result.before == -1);
        CHECK(result.after == -1);
        long long read = 42;
        CHECK_FALSE(gp::ReadQueuePriority((void*)plain, read));
        CHECK(read == 42);

        OxrFakeQueueSetterOnly* setterOnly = [[OxrFakeQueueSetterOnly alloc] init];
        result = gp::ApplyToQueue((void*)setterOnly, 0);
        CHECK_FALSE(result.supported);
        CHECK_FALSE(result.applied);
        CHECK(setterOnly->setCalls == 0);

        OxrFakeQueueOtherTypes* otherTypes = [[OxrFakeQueueOtherTypes alloc] init];
        result = gp::ApplyToQueue((void*)otherTypes, 0);
        CHECK_FALSE(result.supported);
        CHECK(otherTypes->setCalls == 0);
        CHECK_FALSE(gp::ReadQueuePriority((void*)otherTypes, read));

        result = gp::ApplyToQueue(nullptr, 0);
        CHECK_FALSE(result.supported);
        CHECK_FALSE(gp::ReadQueuePriority(nullptr, read));

        gp::BorrowedQueuePriority borrowed;
        result = borrowed.Apply((void*)plain, 0);
        CHECK_FALSE(result.supported);
        CHECK_FALSE(borrowed.Holding());
        borrowed.Restore(); // nothing held: no-op

        [plain release];
        [setterOnly release];
        [otherTypes release];
    }
}

TEST_CASE("gpu_priority on the app's queue holds it and puts the original priority back", "[gpupriority]")
{
    @autoreleasepool
    {
        OxrFakeGpuQueue* queue = [[OxrFakeGpuQueue alloc] init];
        queue->priority = 2; // the app's own choice
        const NSUInteger retainsBefore = [queue retainCount];
        {
            gp::BorrowedQueuePriority borrowed;
            const gp::QueueResult result = borrowed.Apply((void*)queue, 0);
            CHECK(result.applied);
            CHECK(result.before == 2);
            CHECK(queue->priority == 0);
            CHECK(borrowed.Holding());
            CHECK(borrowed.Original() == 2);
            CHECK([queue retainCount] == retainsBefore + 1);

            borrowed.Restore();
            CHECK_FALSE(borrowed.Holding());
            CHECK(queue->priority == 2);
            CHECK([queue retainCount] == retainsBefore);
            borrowed.Restore(); // twice: no-op
            CHECK(queue->sets == std::vector<unsigned long long>{0, 2});
        }
        {
            gp::BorrowedQueuePriority borrowed;
            borrowed.Apply((void*)queue, 1);
            CHECK(queue->priority == 1);
        } // the destructor restores
        CHECK(queue->priority == 2);
        CHECK([queue retainCount] == retainsBefore);

        // A refused set holds nothing; an original outside 0-2 is never written back.
        queue->refuse = YES;
        {
            gp::BorrowedQueuePriority borrowed;
            CHECK_FALSE(borrowed.Apply((void*)queue, 0).applied);
            CHECK_FALSE(borrowed.Holding());
        }
        // An app queue whose original is outside 0-2 could not be put back, so it is not touched at all.
        OxrFakeQueueOddOriginal* odd = [[OxrFakeQueueOddOriginal alloc] init];
        {
            gp::BorrowedQueuePriority borrowed;
            const gp::QueueResult result = borrowed.Apply((void*)odd, 0);
            CHECK(result.supported);
            CHECK_FALSE(result.applied);
            CHECK(result.before == 7);
            CHECK(result.after == 7);
            CHECK_FALSE(borrowed.Holding());
        }
        CHECK(odd->sets.empty());
        CHECK(odd->priority == 7);
        CHECK(odd->invalidSets == 0);
        [odd release];
        [queue release];
    }
}

TEST_CASE("gpu_priority reads the process role without privileges", "[gpupriority]")
{
    const gp::ProcessRole role = gp::ReadProcessRole();
    // Either a role in XNU's range or an errno; the GPU role is readable or refused, never both unset.
    CHECK(((role.role >= 0 && role.role <= 6 && role.roleErrno == 0) || (role.role == -1 && role.roleErrno != 0)));
    CHECK(((role.gpuRole >= 0 && role.gpuRoleErrno == 0) || (role.gpuRole == -1 && role.gpuRoleErrno != 0)));
    const std::string line = gp::DescribeProcessRole(role);
    CHECK(line.rfind("LAB process_role darwin_role=", 0) == 0);
    CHECK(line.find("gpu_role=") != std::string::npos);
    CHECK(line.find("task_role=") != std::string::npos);
}
