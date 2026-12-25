// SPDX-License-Identifier: MPL-2.0
//
// The runtime's VideoEncoder with an encoder that does not answer. VideoToolbox's session functions are defined in this file,
// so the linker binds the runtime to these and no session of the Mac's encoder is opened. The pictures are made by the GPU as
// usual. nm -u on this program must show no _VTCompressionSession function.

#include <catch2/catch_test_macros.hpp>

#include "EncoderHang.h"
#include "VideoEncoder.h"

#import <CoreMedia/CoreMedia.h>
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <VideoToolbox/VideoToolbox.h>

#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

#include <crt_externs.h>
#include <mach-o/dyld.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace oxrsys;
using namespace std::chrono_literals;

namespace
{
struct FakeChip
{
    enum class Mode { Answers, Keeps, Blocks }; // Blocks: the encode call itself does not come back

    struct Session
    {
        VTCompressionOutputCallback callback;
        void* owner;
    };
    struct Picture
    {
        Session session;
        void* cookie;
    };

    std::mutex mutex;
    std::condition_variable changed;
    Mode mode = Mode::Answers;
    std::atomic<bool> hardware{true}; // what new sessions say of themselves
    std::map<const void*, Session> sessions;
    std::vector<Picture> kept;
    // Once each: while the runtime asks for the list of encoders, and in the next creation, which then fails.
    std::function<void()> inList, inFailingCreate;
    int created = 0, pictures = 0, properties = 0, completeCalls = 0, closed = 0;

    static void Answer(const Picture& picture)
    {
        CMSampleBufferRef sample = nullptr; // no data: encoded, and nothing to send
        CMSampleBufferCreateReady(kCFAllocatorDefault, nullptr, nullptr, 0, 0, nullptr, 0, nullptr, &sample);
        picture.session.callback(picture.session.owner, picture.cookie, noErr, 0, sample);
        if (sample != nullptr)
        {
            CFRelease(sample);
        }
    }

    void GiveBack()
    {
        std::vector<Picture> all;
        {
            std::lock_guard<std::mutex> lock(mutex);
            mode = Mode::Answers;
            all.swap(kept);
        }
        for (const Picture& picture : all)
        {
            Answer(picture);
        }
        changed.notify_all();
    }

    int Calls()
    {
        std::lock_guard<std::mutex> lock(mutex);
        return created + pictures + properties + completeCalls + closed;
    }

    int Get(int FakeChip::*value)
    {
        std::lock_guard<std::mutex> lock(mutex);
        return this->*value;
    }

    void Set(Mode value)
    {
        std::lock_guard<std::mutex> lock(mutex);
        mode = value;
    }
};

FakeChip& Chip()
{
    static FakeChip* const chip = new FakeChip();
    return *chip;
}

// Before the runtime reads its folder: the marker of these tests must never be the person's.
const std::string kHome = [] {
    if (getenv("OXRSYS_HANG_SECOND") != nullptr)
    {
        return std::string(getenv("HOME")); // SecondProcess
    }
    const std::string home =
        (std::filesystem::temp_directory_path() / ("oxrsys-hang-home-" + std::to_string(getpid()))).string();
    std::filesystem::create_directories(home + "/Library/Application Support/OXRSys");
    std::ofstream(home + "/Library/Application Support/OXRSys/oxrsys-runtime.toml") << "encoder_helper = \"off\"\n";
    setenv("HOME", home.c_str(), 1);
    return home;
}();

template <class Condition>
bool WaitFor(Condition&& condition, std::chrono::milliseconds timeout = 5000ms)
{
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!condition())
    {
        if (std::chrono::steady_clock::now() >= end)
        {
            return false;
        }
        std::this_thread::sleep_for(5ms);
    }
    return true;
}

struct Stand
{
    id<MTLDevice> device = MTLCreateSystemDefaultDevice();
    id<MTLCommandQueue> queue = [device newCommandQueue];
    std::shared_ptr<std::atomic<int>> answers = std::make_shared<std::atomic<int>>(0);
    std::weak_ptr<void> image; // of the last picture that was taken

    GraphicsContext Graphics() const { return GraphicsContext::Metal((void*)device, (void*)queue); }

    bool Start(VideoEncoder& encoder) const
    {
        return encoder.Initialize(128, 64, 60, 1, Graphics(), oxr::protocol::VideoCodec::H265);
    }

    FrameImageSource Eye() const
    {
        MTLTextureDescriptor* descriptor =
            [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:64 height:64 mipmapped:NO];
        descriptor.usage = MTLTextureUsageShaderRead;
        FrameImageSource source = {};
        source.image = std::shared_ptr<void>((void*)[device newTextureWithDescriptor:descriptor],
                                             [](void* texture) { [(id)texture release]; });
        source.sourceWidth = source.sourceHeight = source.imageWidth = source.imageHeight = 64;
        return source;
    }

    bool Send(VideoEncoder& encoder)
    {
        FrameSource frame = {};
        frame.left = Eye();
        frame.right = Eye();
        const std::weak_ptr<void> sent = frame.left.image;
        const bool submitted =
            encoder.EncodeStereo(std::move(frame), 1'000'000, [](const uint8_t*, size_t, bool, int64_t) {},
                                 [answers = answers](const VideoEncoder::FrameMetrics&) { ++*answers; });
        if (submitted)
        {
            image = sent; // not that of a picture the encoder refused
        }
        return submitted;
    }
};

std::string OwnMarker()
{
    return encoder_hang::MarkerPath(encoder_hang::MarkerDirectory());
}

// This program again, with the same folder: starts one encoder and ends. 0 when that was refused or opened as expected.
int SecondProcess(const char* expected)
{
    char path[4096] = {};
    uint32_t size = sizeof(path);
    if (_NSGetExecutablePath(path, &size) != 0)
    {
        return -1;
    }
    setenv("OXRSYS_HANG_SECOND", expected, 1);
    char name[] = "What a second process of the same start of the Mac gets";
    char* arguments[] = {path, name, nullptr};
    pid_t child = 0;
    const int error = posix_spawn(&child, path, nullptr, nullptr, arguments, *_NSGetEnviron());
    unsetenv("OXRSYS_HANG_SECOND");
    int status = 0;
    if (error != 0 || waitpid(child, &status, 0) != child || !WIFEXITED(status))
    {
        return -1;
    }
    return WEXITSTATUS(status);
}

// Whatever a test did: the next one starts with an encoder that answers.
struct Recover
{
    ~Recover()
    {
        Chip().hardware = true;
        Chip().GiveBack();
        WaitFor([] { return !encoder_hang::IsLate(); });
        encoder_hang::ProcessWatch().ForgetForTesting();
        std::error_code error;
        std::filesystem::remove(OwnMarker(), error);
    }
};
} // namespace

extern "C"
{
OSStatus VTCopyVideoEncoderList(CFDictionaryRef, CFArrayRef* list)
{
    if (const auto once = std::exchange(Chip().inList, nullptr))
    {
        once();
    }
    *list = (CFArrayRef)[@[@{
        (NSString*)kVTVideoEncoderList_CodecType : @(kCMVideoCodecType_HEVC),
        (NSString*)kVTVideoEncoderList_IsHardwareAccelerated : @YES,
    }] retain];
    return noErr;
}

OSStatus VTCompressionSessionCreate(CFAllocatorRef, int32_t, int32_t, CMVideoCodecType, CFDictionaryRef, CFDictionaryRef,
                                    CFAllocatorRef, VTCompressionOutputCallback callback, void* owner,
                                    VTCompressionSessionRef* session)
{
    if (const auto once = std::exchange(Chip().inFailingCreate, nullptr))
    {
        {
            std::lock_guard<std::mutex> lock(Chip().mutex);
            ++Chip().created;
        }
        once();
        return kVTCouldNotFindVideoEncoderErr;
    }
    CFMutableDictionaryRef object = CFDictionaryCreateMutable(kCFAllocatorDefault, 0, nullptr, nullptr);
    std::lock_guard<std::mutex> lock(Chip().mutex);
    ++Chip().created;
    Chip().sessions[object] = {callback, owner};
    *session = (VTCompressionSessionRef)object;
    return noErr;
}

OSStatus VTCompressionSessionPrepareToEncodeFrames(VTCompressionSessionRef)
{
    return noErr;
}

OSStatus VTSessionSetProperty(VTSessionRef, CFStringRef, CFTypeRef)
{
    std::lock_guard<std::mutex> lock(Chip().mutex);
    ++Chip().properties;
    return noErr;
}

OSStatus VTSessionCopyProperty(VTSessionRef, CFStringRef key, CFAllocatorRef, void* value)
{
    if (!CFEqual(key, kVTCompressionPropertyKey_UsingHardwareAcceleratedVideoEncoder))
    {
        return kVTPropertyNotSupportedErr;
    }
    *static_cast<CFBooleanRef*>(value) = (CFBooleanRef)CFRetain(Chip().hardware ? kCFBooleanTrue : kCFBooleanFalse);
    return noErr;
}

OSStatus VTCompressionSessionEncodeFrame(VTCompressionSessionRef session, CVImageBufferRef, CMTime, CMTime, CFDictionaryRef,
                                         void* cookie, VTEncodeInfoFlags*)
{
    FakeChip& chip = Chip();
    std::unique_lock<std::mutex> lock(chip.mutex);
    ++chip.pictures;
    const FakeChip::Picture picture{chip.sessions.at(session), cookie};
    if (chip.mode == FakeChip::Mode::Keeps)
    {
        chip.kept.push_back(picture);
        return noErr;
    }
    chip.changed.wait(lock, [&] { return chip.mode != FakeChip::Mode::Blocks; });
    lock.unlock();
    FakeChip::Answer(picture);
    return noErr;
}

OSStatus VTCompressionSessionCompleteFrames(VTCompressionSessionRef, CMTime)
{
    FakeChip& chip = Chip();
    std::unique_lock<std::mutex> lock(chip.mutex);
    ++chip.completeCalls;
    chip.changed.wait(lock, [&] { return chip.kept.empty() && chip.mode != FakeChip::Mode::Blocks; });
    return noErr;
}

void VTCompressionSessionInvalidate(VTCompressionSessionRef)
{
    std::lock_guard<std::mutex> lock(Chip().mutex);
    ++Chip().closed;
}
}

TEST_CASE("After a hang the encoder is asked for nothing more, and the application can go on", "[encoder][hang]")
{
    @autoreleasepool
    {
        for (const FakeChip::Mode mode : {FakeChip::Mode::Keeps, FakeChip::Mode::Blocks})
        {
            INFO("the encode call " << (mode == FakeChip::Mode::Blocks ? "blocks" : "returns"));
            Recover recover;
            Stand stand;
            const int createdBefore = Chip().Get(&FakeChip::created);
            auto encoder = std::make_shared<VideoEncoder>();
            REQUIRE(stand.Start(*encoder));
            REQUIRE(Chip().Get(&FakeChip::created) == createdBefore + 1); // the stand-in, not the Mac's encoder
            REQUIRE(encoder->EncoderHelperPid() == -1);
            Chip().Set(mode);
            const int before = Chip().Get(&FakeChip::pictures);
            REQUIRE(stand.Send(*encoder));
            REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
            REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));
            CHECK(std::filesystem::exists(OwnMarker()));

            const int calls = Chip().Calls();
            const auto started = std::chrono::steady_clock::now();
            CHECK_FALSE(stand.Send(*encoder));
            encoder->SetBitrate(2);
            CHECK_FALSE(encoder->FlushPendingFrames());
            {
                VideoEncoder another;
                CHECK_FALSE(stand.Start(another));
                CHECK_FALSE(another.InitializeFrom(encoder->GetSessionSettings(), stand.Graphics()));
            } // and its destructor does not wait or end the process
            CHECK_FALSE(encoder->Shutdown());
            CHECK_FALSE(stand.image.expired());
            CHECK(encoder_hang::DrainOrLeave(encoder, 500ms));
            CHECK(encoder == nullptr);
            CHECK(stand.image.expired()); // the application may destroy its images
            CHECK(std::chrono::steady_clock::now() - started < 1s);
            CHECK(Chip().Calls() == calls);
            CHECK(*stand.answers == 0);

            // It was only very slow.
            Chip().GiveBack();
            CHECK(WaitFor([&] { return *stand.answers == 1; }));
            CHECK(WaitFor([] { return !encoder_hang::Hangs(); }));
            CHECK(std::filesystem::exists(OwnMarker()));
            // The encoder that was left behind may still be open: no other one is opened, whatever the marker says.
            std::filesystem::remove(OwnMarker());
            const int createdAfter = Chip().Get(&FakeChip::created);
            VideoEncoder next;
            CHECK_FALSE(stand.Start(next));
            CHECK(Chip().Get(&FakeChip::created) == createdAfter);
            [stand.queue release];
        }
    }
}

TEST_CASE("An encoder that is closed while it hangs is left behind after 2 s", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto encoder = std::make_shared<VideoEncoder>();
        REQUIRE(stand.Start(*encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures), closedBefore = Chip().Get(&FakeChip::closed);
        REQUIRE(stand.Send(*encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));

        const auto started = std::chrono::steady_clock::now();
        CHECK_FALSE(encoder_hang::DrainOrLeave(encoder, 200ms)); // not a hang yet: kept for another try
        REQUIRE(encoder != nullptr);
        CHECK(encoder_hang::TryToEnd([&] { return encoder_hang::DrainOrLeave(encoder, 500ms); }));
        CHECK(encoder == nullptr);
        CHECK(std::chrono::steady_clock::now() - started >= 1900ms);
        CHECK(Chip().Get(&FakeChip::closed) == closedBefore);
        [stand.queue release];
    }
}

TEST_CASE("An idle encoder whose session does not close is left behind too, and nothing is aborted", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto encoder = std::make_shared<VideoEncoder>();
        REQUIRE(stand.Start(*encoder));
        Chip().Set(FakeChip::Mode::Blocks); // no picture is in it: only CompleteFrames does not come back
        const int closedBefore = Chip().Get(&FakeChip::closed);
        const int64_t started = encoder_hang::NowNs();
        // As StreamingServer::Stop, called again by the destructors. False here is what they answer with std::terminate.
        CHECK(encoder_hang::TryToEnd([&] { return encoder_hang::DrainOrLeave(encoder, 500ms); }));
        CHECK(encoder == nullptr);
        CHECK(encoder_hang::NowNs() - started < 3'000'000'000); // seen as a hang, not by the last try
        CHECK(encoder_hang::Hangs());
        CHECK(std::filesystem::exists(OwnMarker()));
        CHECK(encoder_hang::ProcessWatch().HoldLeftNs(encoder_hang::NowNs()) > 200'000'000'000); // the process' end waits
        Chip().GiveBack();
        // The closing goes on by itself. The marker stays: only a restart of the Mac or a person ends its effect.
        CHECK(WaitFor([&] { return Chip().Get(&FakeChip::closed) == closedBefore + 1; }));
        CHECK(WaitFor([] { return !encoder_hang::Hangs(); }));
        CHECK(std::filesystem::exists(OwnMarker()));
        [stand.queue release];
    }
}

TEST_CASE("The last owner of a hanging encoder can let go of it", "[encoder][hang]")
{
    // As at a connection: whatever way the runtime loses the encoder, the application goes on.
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto encoder = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(*encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));
        const int calls = Chip().Calls();

        auto dropped = std::make_shared<std::atomic<bool>>(false);
        std::thread([dropped, encoder = std::move(encoder)]() mutable {
            encoder.reset();
            dropped->store(true);
        }).detach();
        CHECK(WaitFor([&] { return dropped->load(); }, 2000ms));
        CHECK(stand.image.expired());
        CHECK(Chip().Calls() == calls);
        Chip().GiveBack(); // its late answer finds the encoder still there
        CHECK(WaitFor([&] { return *stand.answers == 1; }));
        CHECK(WaitFor([&] { return dropped->load(); }));
        [stand.queue release];
    }
}

TEST_CASE("A late picture holds up the end of its session, and the session ends in order", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        VideoEncoder encoder;
        REQUIRE(stand.Start(encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::IsLate(); }));
        const int calls = Chip().Calls();
        CHECK_FALSE(encoder.Shutdown(100ms));
        CHECK(Chip().Calls() == calls); // neither CompleteFrames nor Invalidate beside a late picture
        CHECK_FALSE(encoder_hang::Hangs());
        Chip().GiveBack();
        CHECK(encoder.Shutdown(5s));
        CHECK(*stand.answers == 1);
        CHECK_FALSE(std::filesystem::exists(OwnMarker()));
        [stand.queue release];
    }
}

TEST_CASE("A new encoder that is dropped unused during a hang does not hold up the application or end it", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto current = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*current));
        // Its session is open before the hang, as in a change of size, and closing it blocks too: the stand-in's CompleteFrames
        // waits for every picture in the encoder.
        auto renewed = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*renewed));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(*current));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));

        // On a thread of its own: without the repair it does not come back in time.
        auto dropped = std::make_shared<std::atomic<bool>>(false);
        std::thread([dropped, encoder = std::move(renewed)]() mutable {
            encoder.reset();
            dropped->store(true);
        }).detach();
        CHECK(WaitFor([&] { return dropped->load(); }, 2000ms));
        CHECK(encoder_hang::DrainOrLeave(current, 500ms));
        Chip().GiveBack();
        CHECK(WaitFor([&] { return dropped->load(); }));
        [stand.queue release];
    }
}

TEST_CASE("Pictures that ask for a new session during a hang do not fill the log", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto current = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*current));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(*current));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));

        auto lines = std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(1000);
        spdlog::default_logger()->sinks().push_back(lines);
        const int calls = Chip().Calls();
        encoder_hang::Retry retry; // as EncodeThread has one for packed alpha
        for (int picture = 0; picture < 90; ++picture)
        {
            if (retry.May())
            {
                VideoEncoder encoder;
                CHECK_FALSE(stand.Start(encoder));
            }
        }
        spdlog::default_logger()->sinks().pop_back();
        CHECK(lines->last_raw().size() == 1);
        CHECK(Chip().Calls() == calls);
        CHECK(encoder_hang::DrainOrLeave(current, 500ms));
        [stand.queue release];
    }
}

TEST_CASE("The marker of another run stops a new session until it is deleted", "[encoder][hang]")
{
    @autoreleasepool
    {
        Stand stand;
        encoder_hang::WriteMarker(encoder_hang::MarkerDirectory(), encoder_hang::BootId());
        const int calls = Chip().Calls();
        VideoEncoder encoder;
        CHECK_FALSE(stand.Start(encoder));
        CHECK(Chip().Calls() == calls);
        std::filesystem::remove(OwnMarker());
        CHECK(stand.Start(encoder));
        CHECK(encoder.Shutdown());
        [stand.queue release];
    }
}

TEST_CASE("After a hang the connection is lost, the pictures come back late, and the headset connects again: refused",
          "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        const int createdBefore = Chip().Get(&FakeChip::created);
        auto encoder = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(*encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));
        const int closedBefore = Chip().Get(&FakeChip::closed);
        CHECK(encoder_hang::DrainOrLeave(encoder, 500ms)); // as HandleClientDisconnect
        CHECK(encoder == nullptr);
        Chip().GiveBack();
        REQUIRE(WaitFor([&] { return *stand.answers == 1; }));
        REQUIRE(WaitFor([] { return !encoder_hang::IsLate(); }));

        for (int connection = 0; connection < 3; ++connection) // the headset asks again and again
        {
            auto next = encoder_hang::MakeDroppable<VideoEncoder>();
            CHECK_FALSE(stand.Start(*next));
        }
        CHECK(Chip().Get(&FakeChip::created) == createdBefore + 1);
        CHECK(Chip().Get(&FakeChip::closed) == closedBefore); // the first one is still open: two would have been
        CHECK(std::filesystem::exists(OwnMarker()));
        CHECK(SecondProcess("refused") == 0);
        [stand.queue release];
    }
}

TEST_CASE("After a hang that was only slow the session that is open goes on, and no other one is opened", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        VideoEncoder encoder;
        REQUIRE(stand.Start(encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures), created = Chip().Get(&FakeChip::created);
        REQUIRE(stand.Send(encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        REQUIRE(WaitFor([] { return encoder_hang::Hangs(); }));
        Chip().GiveBack();
        REQUIRE(WaitFor([&] { return *stand.answers == 1; }));
        REQUIRE(WaitFor([] { return !encoder_hang::IsLate(); }));
        CHECK(stand.Send(encoder));
        CHECK(WaitFor([&] { return *stand.answers == 2; }));
        for (const bool marker : {true, false}) // the marker alone must not be what stops it: a person may delete it
        {
            INFO((marker ? "with the marker" : "the marker is deleted"));
            CHECK(std::filesystem::exists(OwnMarker()));
            if (!marker)
            {
                std::filesystem::remove(OwnMarker());
            }
            VideoEncoder another;
            CHECK_FALSE(another.InitializeFrom(encoder.GetSessionSettings(), stand.Graphics()));
        }
        CHECK(Chip().Get(&FakeChip::created) == created);
        CHECK(encoder.Shutdown());
        [stand.queue release];
    }
}

TEST_CASE("After an encoder was left behind without a hang, this process opens no other one", "[encoder][hang]")
{
    @autoreleasepool
    {
        for (const bool destructor : {true, false})
        {
            INFO((destructor ? "by the last try of a destructor" : "by its last owner"));
            Recover recover;
            Stand stand;
            auto encoder = encoder_hang::MakeDroppable<VideoEncoder>();
            REQUIRE(stand.Start(*encoder));
            Chip().Set(FakeChip::Mode::Keeps);
            const int before = Chip().Get(&FakeChip::pictures), created = Chip().Get(&FakeChip::created);
            REQUIRE(stand.Send(*encoder));
            REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
            if (destructor)
            {
                encoder_hang::LastTry() = true; // as TryToEnd does after its eighth try
                CHECK(encoder_hang::DrainOrLeave(encoder, 50ms));
                encoder_hang::LastTry() = false;
            }
            encoder.reset(); // without the destructor's try: waits 0.5 s and leaves it
            Chip().GiveBack();
            REQUIRE(WaitFor([&] { return *stand.answers == 1; }));
            CHECK_FALSE(encoder_hang::IsLate());
            CHECK_FALSE(std::filesystem::exists(OwnMarker())); // it never was a hang
            VideoEncoder next;
            CHECK_FALSE(stand.Start(next));
            CHECK(Chip().Get(&FakeChip::created) == created);
            [stand.queue release];
        }
    }
}

TEST_CASE("A headset that disconnects and connects again gets a new encoder every time", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        const int created = Chip().Get(&FakeChip::created), closed = Chip().Get(&FakeChip::closed);
        CHECK(SecondProcess("opened") == 0);
        for (int connection = 1; connection <= 6; ++connection)
        {
            auto encoder = encoder_hang::MakeDroppable<VideoEncoder>();
            REQUIRE(stand.Start(*encoder));
            REQUIRE(stand.Send(*encoder));
            REQUIRE(WaitFor([&] { return *stand.answers == connection; }));
            CHECK(encoder_hang::DrainOrLeave(encoder, 500ms));
            CHECK(encoder == nullptr);
            CHECK(Chip().Get(&FakeChip::created) == created + connection);
            CHECK(Chip().Get(&FakeChip::closed) == closed + connection); // closed before the next one opens
        }
        CHECK_FALSE(std::filesystem::exists(OwnMarker()));
        [stand.queue release];
    }
}

TEST_CASE("A picture of another encoder that becomes late while an encoder starts stops its session", "[encoder][hang]")
{
    @autoreleasepool
    {
        for (const bool late : {false, true})
        {
            for (const bool relaxed : {false, true})
            {
                INFO((late ? "late" : "in time") << (relaxed ? ", between the required and the relaxed session"
                                                             : ", between the first question and the session"));
                Recover recover;
                Stand stand;
                encoder_hang::Watch& watch = encoder_hang::ProcessWatch();
                uint64_t picture = 0;
                const auto submit = [&] { picture = watch.Submitted(encoder_hang::NowNs() - (late ? 600'000'000 : 0)); };
                (relaxed ? Chip().inFailingCreate : Chip().inList) = submit;
                const int created = Chip().Get(&FakeChip::created);
                VideoEncoder encoder;
                CHECK(stand.Start(encoder) == !late);
                CHECK(picture != 0);
                CHECK(Chip().Get(&FakeChip::created) == created + (relaxed ? 1 : 0) + (late ? 0 : 1));
                Chip().inList = nullptr;
                Chip().inFailingCreate = nullptr;
                watch.Answered(picture, encoder_hang::NowNs(), true);
                CHECK(encoder.Shutdown());
                if (late) // it was no hang and nothing was left behind
                {
                    CHECK(stand.Start(encoder));
                    CHECK(encoder.Shutdown());
                }
                [stand.queue release];
            }
        }
    }
}

TEST_CASE("An encoder that becomes slow is renewed only with encoder_renewal; without it the log says so once", "[encoder][watchdog]")
{
    @autoreleasepool
    {
        for (const bool renewal : {false, true})
        {
            INFO("encoder_renewal = " << renewal);
            Recover recover;
            Stand stand;
            const int created = Chip().Get(&FakeChip::created);
            VideoEncoder first;
            REQUIRE(stand.Start(first));
            VideoEncoder::SessionSettings settings = first.GetSessionSettings();
            CHECK(first.Shutdown());
            settings.config.encoderRealtime = "unset";
            CHECK_FALSE(settings.config.encoderRenewal); // nobody has to switch it off
            settings.config.encoderRenewal = renewal;
            VideoEncoder encoder;
            REQUIRE(encoder.InitializeFrom(settings, stand.Graphics()));
            REQUIRE(encoder.RealTimeUnset());

            auto lines = std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(1000);
            spdlog::default_logger()->sinks().push_back(lines);
            int asked = 0;
            // 90 pictures a second in made-up time: 3 s fast, then 12 s slow.
            for (int picture = 0; picture < 15 * 90; ++picture)
            {
                VideoEncoder::FrameMetrics metrics;
                metrics.encodeDoneNs = 1'000'000'000 + picture * 11'111'111ll;
                metrics.callbackLatencyMs = picture < 3 * 90 ? 7.0 : 20.0;
                if (encoder.ObserveStallWatchdog(metrics)) // the server renews the encoder when this is true
                {
                    ++asked;
                    VideoEncoder renewed;
                    CHECK(renewed.InitializeFrom(encoder.GetSessionSettings(), stand.Graphics()));
                    CHECK(renewed.Shutdown());
                }
            }
            spdlog::default_logger()->sinks().pop_back();
            int trips = 0, off = 0;
            for (const auto& line : lines->last_raw())
            {
                const std::string text(line.payload.data(), line.payload.size());
                trips += text.find("80 % of the frames of 2 s above") != std::string::npos;
                off += text.find("encoder_renewal is off") != std::string::npos;
            }
            CHECK(trips == 1);
            CHECK(off == (renewal ? 0 : 1));
            CHECK(asked == (renewal ? 1 : 0));
            CHECK(Chip().Get(&FakeChip::created) == created + 2 + (renewal ? 1 : 0));
            CHECK(encoder.Shutdown());
            [stand.queue release];
        }
    }
}

TEST_CASE("A headset that goes away with a picture in the encoder: its session is asked for nothing until the picture is out",
          "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        auto encoder = encoder_hang::MakeDroppable<VideoEncoder>();
        REQUIRE(stand.Start(*encoder));
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures);
        REQUIRE(stand.Send(*encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        const int completeCalls = Chip().Get(&FakeChip::completeCalls), closed = Chip().Get(&FakeChip::closed);
        std::this_thread::sleep_for(100ms);
        REQUIRE_FALSE(encoder_hang::IsLate());

        CHECK_FALSE(encoder->Shutdown(200ms));
        CHECK_FALSE(encoder_hang::IsLate()); // that was before the picture was late
        CHECK(Chip().Get(&FakeChip::completeCalls) == completeCalls);
        CHECK(Chip().Get(&FakeChip::closed) == closed);

        SECTION("the picture comes back while it waits: closed once")
        {
            std::thread chip([] {
                std::this_thread::sleep_for(50ms);
                Chip().GiveBack();
            });
            CHECK(encoder->Shutdown(5s));
            chip.join();
            CHECK(*stand.answers == 1);
            CHECK(Chip().Get(&FakeChip::completeCalls) == completeCalls + 1);
            CHECK(Chip().Get(&FakeChip::closed) == closed + 1);
            CHECK(encoder_hang::ProcessWatch().OpensNoMore() == false);
        }
        SECTION("it does not come back: left behind after 2 s")
        {
            CHECK(encoder_hang::TryToEnd([&] { return encoder_hang::DrainOrLeave(encoder, 500ms); }));
            CHECK(encoder == nullptr);
            CHECK(encoder_hang::Hangs());
            CHECK(Chip().Get(&FakeChip::completeCalls) == completeCalls);
            CHECK(Chip().Get(&FakeChip::closed) == closed);
        }
        [stand.queue release];
    }
}

TEST_CASE("A software session that keeps a picture until it is asked for it is closed as before", "[encoder][hang]")
{
    @autoreleasepool
    {
        Recover recover;
        Stand stand;
        Chip().hardware = false;
        VideoEncoder encoder;
        REQUIRE(stand.Start(encoder));
        REQUIRE_FALSE(encoder.InProcessSessionUsesHardware());
        Chip().Set(FakeChip::Mode::Keeps);
        const int before = Chip().Get(&FakeChip::pictures), completeCalls = Chip().Get(&FakeChip::completeCalls);
        REQUIRE(stand.Send(encoder));
        REQUIRE(WaitFor([&] { return Chip().Get(&FakeChip::pictures) == before + 1; }));
        std::atomic<bool> closed{false};
        std::thread end([&] { closed = encoder.Shutdown(5s); });
        CHECK(WaitFor([&] { return Chip().Get(&FakeChip::completeCalls) == completeCalls + 1; }, 2000ms));
        Chip().GiveBack();
        end.join();
        CHECK(closed);
        CHECK(*stand.answers == 1);
        [stand.queue release];
    }
}

TEST_CASE("What a second process of the same start of the Mac gets", "[.second-process]")
{
    @autoreleasepool
    {
        const char* expected = getenv("OXRSYS_HANG_SECOND");
        REQUIRE(expected != nullptr); // only from SecondProcess
        Stand stand;
        VideoEncoder encoder;
        const bool opened = std::string(expected) == "opened";
        CHECK(stand.Start(encoder) == opened);
        CHECK(Chip().Get(&FakeChip::created) == (opened ? 1 : 0));
        CHECK(encoder.Shutdown());
        [stand.queue release];
    }
}
