// SPDX-License-Identifier: MPL-2.0

// The Mac's side of keep_gpu_steady: its commands, its heat and its power. Manual retain and release, as in the other
// files of the runtime.

#include "GpuSteady.h"

#import <Foundation/Foundation.h>
#import <IOKit/ps/IOPSKeys.h>
#import <IOKit/ps/IOPowerSources.h>
#import <Metal/Metal.h>

#include <algorithm>
#include <dlfcn.h>
#include <mach-o/loader.h>
#include <utility>

namespace oxrsys::gpu_steady
{
namespace
{

// A chain of dependent multiply-adds per thread, no memory but one word at the end that keeps the compiler from leaving
// it out. The bound is a constant of the command, so it always ends.
constexpr const char* kSource = R"(
#include <metal_stdlib>
using namespace metal;
kernel void oxrsys_gpu_steady(device float* result [[buffer(0)]],
                              constant uint& loops [[buffer(1)]],
                              uint thread_index [[thread_position_in_grid]])
{
    float x = 0.5f + float(thread_index);
    for (uint i = 0; i < loops; ++i)
    {
        x = fma(x, 0.99991f, 0.0001f * float(i & 7u));
    }
    result[thread_index] = x;
}
)";

class MetalChip final : public Chip
{
public:
    explicit MetalChip(const Load& load) : load_(load) {}

    ~MetalChip() override
    {
        // A command still running keeps what it needs itself: Metal retains the pipeline and the buffer, its completion
        // handler the state.
        [buffer_ release];
        [queue_ release];
        [pipeline_ release];
        [device_ release];
    }

    bool Prepare(std::string& error) override
    {
        @autoreleasepool
        {
            if (!KeepLibraryLoaded(reinterpret_cast<const void*>(&MakeMetalChip)))
            {
                error = "macOS does not keep the runtime's library in memory";
                return false;
            }
            device_ = MTLCreateSystemDefaultDevice();
            if (device_ == nil)
            {
                error = "no Metal device";
                return false;
            }
            NSError* metalError = nil;
            id<MTLLibrary> library = [device_ newLibraryWithSource:@(kSource) options:nil error:&metalError];
            id<MTLFunction> function = [library newFunctionWithName:@"oxrsys_gpu_steady"];
            if (function != nil)
            {
                pipeline_ = [device_ newComputePipelineStateWithFunction:function error:&metalError];
            }
            [function release];
            [library release];
            if (pipeline_ == nil)
            {
                const char* text = metalError.localizedDescription.UTF8String;
                error = text != nullptr ? text : "the filler's program does not compile";
                return false;
            }
            if (load_.threadsPerGroup == 0 || load_.groups == 0 || load_.inFlight == 0 ||
                load_.threadsPerGroup > pipeline_.maxTotalThreadsPerThreadgroup)
            {
                error = "the filler's size does not fit this chip";
                return false;
            }
            // A queue of its own: the commands never stand before one of the application, the copy or the overlay.
            queue_ = [device_ newCommandQueue];
            queue_.label = @"oxrsys gpu steady";
            buffer_ = [device_ newBufferWithLength:sizeof(float) * load_.threadsPerGroup * load_.groups
                                           options:MTLResourceStorageModePrivate];
            if (queue_ == nil || buffer_ == nil)
            {
                error = "no Metal queue or buffer";
                return false;
            }
            return true;
        }
    }

    Result Submit(std::chrono::milliseconds timeout) override
    {
        {
            std::unique_lock<std::mutex> lock(state_->mutex);
            const bool room = state_->changed.wait_for(
                lock, timeout, [this] { return state_->failed || state_->inFlight < load_.inFlight; });
            if (state_->failed)
            {
                return Result::Failed;
            }
            if (!room)
            {
                return Result::Late;
            }
            ++state_->inFlight;
        }
        @autoreleasepool
        {
            id<MTLCommandBuffer> commands = [queue_ commandBuffer];
            id<MTLComputeCommandEncoder> encoder = [commands computeCommandEncoder];
            if (encoder == nil)
            {
                std::lock_guard<std::mutex> lock(state_->mutex);
                --state_->inFlight;
                state_->failed = true;
                return Result::Failed;
            }
            [encoder setComputePipelineState:pipeline_];
            [encoder setBuffer:buffer_ offset:0 atIndex:0];
            [encoder setBytes:&load_.loops length:sizeof(load_.loops) atIndex:1];
            [encoder dispatchThreadgroups:MTLSizeMake(load_.groups, 1, 1)
                    threadsPerThreadgroup:MTLSizeMake(load_.threadsPerGroup, 1, 1)];
            [encoder endEncoding];
            std::shared_ptr<State> state = state_; // the handler may come after this object is gone
            [commands addCompletedHandler:^(id<MTLCommandBuffer> done) {
                {
                    std::lock_guard<std::mutex> lock(state->mutex);
                    --state->inFlight;
                    if (done.status != MTLCommandBufferStatusCompleted)
                    {
                        state->failed = true;
                    }
                    else
                    {
                        const double start = done.GPUStartTime;
                        const double end = done.GPUEndTime;
                        ++state->totals.commands;
                        state->totals.commandSeconds += end - start;
                        state->totals.coveredSeconds += std::max(0.0, end - std::max(start, state->lastEnd));
                        state->lastEnd = std::max(state->lastEnd, end);
                    }
                }
                state->changed.notify_all();
            }];
            [commands commit];
        }
        return Result::Submitted;
    }

    bool Drain(std::chrono::milliseconds timeout) override
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        return state_->changed.wait_for(lock, timeout, [this] { return state_->inFlight == 0; });
    }

    Totals TakeTotals() override
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return std::exchange(state_->totals, {});
    }

private:
    struct State
    {
        std::mutex mutex;
        std::condition_variable changed;
        uint32_t inFlight = 0;
        bool failed = false;
        Totals totals;
        double lastEnd = 0.0;
    };

    const Load load_;
    std::shared_ptr<State> state_ = std::make_shared<State>();
    id<MTLDevice> device_ = nil;
    id<MTLComputePipelineState> pipeline_ = nil;
    id<MTLCommandQueue> queue_ = nil;
    id<MTLBuffer> buffer_ = nil;
};

} // namespace

std::unique_ptr<Chip> MakeMetalChip(const Load& load)
{
    return std::make_unique<MetalChip>(load);
}

bool KeepLibraryLoaded(const void* address)
{
    Dl_info library = {};
    if (dladdr(address, &library) == 0 || library.dli_fname == nullptr || library.dli_fbase == nullptr)
    {
        return false;
    }
    if (static_cast<const mach_header*>(library.dli_fbase)->filetype == MH_EXECUTE)
    {
        return true; // the program itself, as in the tests, is never unloaded
    }
    // The reference is kept on purpose. Today macOS would keep the runtime anyway, because it has thread-local
    // variables (dlclose(3)); that is no promise of this code's.
    return dlopen(library.dli_fname, RTLD_LAZY | RTLD_NOLOAD | RTLD_NODELETE) != nullptr;
}

Conditions ReadMacConditions()
{
    Conditions conditions;
    @autoreleasepool
    {
        NSProcessInfo* process = [NSProcessInfo processInfo];
        conditions.heat = HeatFromThermalState(process.thermalState);
        conditions.lowPowerMode = process.lowPowerModeEnabled;

        if (CFTypeRef sources = IOPSCopyPowerSourcesInfo())
        {
            PowerReading reading;
            if (CFStringRef providing = IOPSGetProvidingPowerSourceType(sources)) // belongs to sources, as below
            {
                reading.providing = ((__bridge NSString*)providing).UTF8String;
            }
            CFArrayRef list = IOPSCopyPowerSourcesList(sources);
            for (CFIndex i = 0; list != nullptr && i < CFArrayGetCount(list); ++i)
            {
                NSDictionary* source =
                    (__bridge NSDictionary*)IOPSGetPowerSourceDescription(sources, CFArrayGetValueAtIndex(list, i));
                if ([source[@kIOPSTypeKey] isEqual:@kIOPSInternalBatteryType] && [source[@kIOPSIsPresentKey] boolValue])
                {
                    reading.battery = true;
                    reading.current = [source[@kIOPSCurrentCapacityKey] intValue];
                    reading.max = [source[@kIOPSMaxCapacityKey] intValue];
                    reading.charging = [source[@kIOPSIsChargingKey] boolValue];
                }
            }
            if (list != nullptr)
            {
                CFRelease(list);
            }
            CFRelease(sources);
            SetPower(conditions, reading);
        }
    }
    return conditions;
}

} // namespace oxrsys::gpu_steady
