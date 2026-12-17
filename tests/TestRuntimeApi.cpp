// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <openxr/openxr.h>
#include <openxr/openxr_loader_negotiation.h>
#include "OpenXRPlatform.h"
#include <HandOrientationPacking.h>
#include <Protocol.h>
#include <lab/lab_records.h>

#include <algorithm>
#include <array>
#include <set>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
#include <map>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <CoreFoundation/CFNumber.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <libproc.h>
#include <mach/mach.h>
#include <mach/thread_policy.h>
#include <poll.h>
#include <pthread.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <unistd.h>

using Catch::Matchers::WithinAbs;

namespace
{

static constexpr const char* UNITY_METAL_ENABLE_EXTENSION_ALIAS = "XR_KHRX2_metal_enable";
static constexpr const char* UNITY_METAL_GRAPHICS_REQUIREMENTS_FUNCTION_ALIAS =
    "xrGetMetalGraphicsRequirementsKHRX2";
static constexpr const char* XR_LOCATE_SPACES_KHR_FUNCTION_ALIAS = "xrLocateSpacesKHR";

extern "C" void* OxrsysTestCreateMetalCommandQueue();
extern "C" void OxrsysTestReleaseMetalObject(void* object);

class TestMetalCommandQueue
{
public:
    TestMetalCommandQueue()
        : queue_(OxrsysTestCreateMetalCommandQueue())
    {
        REQUIRE(queue_ != nullptr);
    }

    ~TestMetalCommandQueue()
    {
        OxrsysTestReleaseMetalObject(queue_);
    }

    TestMetalCommandQueue(const TestMetalCommandQueue&) = delete;
    TestMetalCommandQueue& operator=(const TestMetalCommandQueue&) = delete;

    void* Get() const
    {
        return queue_;
    }

private:
    void* queue_ = nullptr;
};

void CheckXr(XrResult result, const char* expression)
{
    INFO(expression);
    REQUIRE(result == XR_SUCCESS);
}

#define XR_CHECK(expr) CheckXr((expr), #expr)

void CheckXrBeginFrame(XrResult result, const char* expression)
{
    INFO(expression);
    REQUIRE((result == XR_SUCCESS || result == XR_FRAME_DISCARDED));
}

#define XR_BEGIN_FRAME_CHECK(expr) CheckXrBeginFrame((expr), #expr)

PFN_xrVoidFunction GetProc(XrInstance instance, const char* name)
{
    PFN_xrVoidFunction function = nullptr;
    XR_CHECK(xrGetInstanceProcAddr(instance, name, &function));
    REQUIRE(function != nullptr);
    return function;
}

std::filesystem::path RuntimeConfigPath()
{
    const char* home = std::getenv("HOME");
    REQUIRE(home != nullptr);
    return std::filesystem::path(home) /
           "Library/Application Support/OXRSys/oxrsys-runtime.toml";
}

// WriteRuntimeConfig replaces the user's real runtime config; a test that calls it holds one of these, which puts the
// file back (or removes it, if there was none) when the test ends, failed REQUIREs included.
class RuntimeConfigRestore
{
public:
    RuntimeConfigRestore() : path_(RuntimeConfigPath())
    {
        std::ifstream file(path_, std::ios::binary);
        if (file.is_open())
        {
            existed_ = true;
            saved_.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
        }
    }
    ~RuntimeConfigRestore()
    {
        if (existed_)
        {
            std::ofstream file(path_, std::ios::binary | std::ios::trunc);
            file << saved_;
        }
        else
        {
            std::error_code ignored;
            std::filesystem::remove(path_, ignored);
        }
        // The runtime looks at the file at most every 250 ms. Without this the next test in the same
        // process would start with this test's settings.
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    RuntimeConfigRestore(const RuntimeConfigRestore&) = delete;
    RuntimeConfigRestore& operator=(const RuntimeConfigRestore&) = delete;

private:
    std::filesystem::path path_;
    std::string saved_;
    bool existed_ = false;
};

void WriteRuntimeConfig(bool passthroughEnabled, bool appAlphaBlendPassthrough = false)
{
    const std::filesystem::path path = RuntimeConfigPath();
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file(path);
    REQUIRE(file.is_open());
    file << "[streaming]\n"
         << "passthrough_enabled = "
         << (passthroughEnabled ? "true" : "false")
         << "\n"
         << "app_alpha_blend_passthrough = "
         << (appAlphaBlendPassthrough ? "true" : "false")
         << "\n"
         << "[logging]\n"
         << "file_logging = false\n";
    file.close();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
}

void WriteRuntimeTransportConfig(const char* transport, const char* extra = "")
{
    const std::filesystem::path path = RuntimeConfigPath();
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file(path);
    REQUIRE(file.is_open());
    file << "[streaming]\n"
         << "transport = \"" << transport << "\"\n"
         << extra
         << "[logging]\n"
         << "file_logging = false\n";
    file.close();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
}

std::vector<XrEnvironmentBlendMode> EnumerateBlendModes(XrInstance instance,
                                                        XrSystemId systemId)
{
    uint32_t count = 0;
    XR_CHECK(xrEnumerateEnvironmentBlendModes(
        instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &count, nullptr));
    std::vector<XrEnvironmentBlendMode> modes(count);
    XR_CHECK(xrEnumerateEnvironmentBlendModes(
        instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,
        count, &count, modes.data()));
    modes.resize(count);
    return modes;
}

int64_t SelectColorSwapchainFormat(XrSession session)
{
    uint32_t formatCount = 0;
    XR_CHECK(xrEnumerateSwapchainFormats(session, 0, &formatCount, nullptr));
    REQUIRE(formatCount > 0);

    std::vector<int64_t> formats(formatCount);
    XR_CHECK(xrEnumerateSwapchainFormats(session, formatCount, &formatCount, formats.data()));
    return formats.front();
}

XrSwapchain CreateColorSwapchain(XrSession session, int64_t format, XrSwapchainCreateFlags createFlags = 0)
{
    XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
    createInfo.createFlags = createFlags;
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    createInfo.format = format;
    createInfo.sampleCount = 1;
    createInfo.width = 16;
    createInfo.height = 16;
    createInfo.faceCount = 1;
    createInfo.arraySize = 1;
    createInfo.mipCount = 1;

    XrSwapchain swapchain = XR_NULL_HANDLE;
    XR_CHECK(xrCreateSwapchain(session, &createInfo, &swapchain));
    return swapchain;
}

XrBool32 XRAPI_PTR CountingDebugUtilsCallback(
    XrDebugUtilsMessageSeverityFlagsEXT /*messageSeverity*/,
    XrDebugUtilsMessageTypeFlagsEXT /*messageTypes*/,
    const XrDebugUtilsMessengerCallbackDataEXT* /*callbackData*/,
    void* userData)
{
    auto* callbackCount = static_cast<uint32_t*>(userData);
    if (callbackCount == nullptr)
    {
        return XR_FALSE;
    }
    ++(*callbackCount);
    return XR_FALSE;
}

struct CapturedDebugUtilsMessage
{
    std::string messageId;
    std::vector<std::string> objectNames;
    std::vector<std::string> sessionLabels;
};

XrBool32 XRAPI_PTR CaptureDebugUtilsCallback(
    XrDebugUtilsMessageSeverityFlagsEXT /*messageSeverity*/,
    XrDebugUtilsMessageTypeFlagsEXT /*messageTypes*/,
    const XrDebugUtilsMessengerCallbackDataEXT* callbackData,
    void* userData)
{
    auto* capturedMessage = static_cast<CapturedDebugUtilsMessage*>(userData);
    if (capturedMessage == nullptr || callbackData == nullptr)
    {
        return XR_FALSE;
    }

    capturedMessage->messageId = callbackData->messageId != nullptr ? callbackData->messageId : "";
    capturedMessage->objectNames.clear();
    capturedMessage->sessionLabels.clear();

    for (uint32_t i = 0; i < callbackData->objectCount; ++i)
    {
        const char* objectName = callbackData->objects[i].objectName;
        capturedMessage->objectNames.emplace_back(objectName != nullptr ? objectName : "");
    }

    for (uint32_t i = 0; i < callbackData->sessionLabelCount; ++i)
    {
        const char* labelName = callbackData->sessionLabels[i].labelName;
        capturedMessage->sessionLabels.emplace_back(labelName != nullptr ? labelName : "");
    }

    return XR_FALSE;
}

struct RuntimeSessionContext
{
    explicit RuntimeSessionContext(std::initializer_list<const char*> extensions, bool beginSession = true,
                                   XrVersion apiVersion = XR_CURRENT_API_VERSION)
        : enabledExtensions(extensions)
    {
        XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
        std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_api_tests",
                     XR_MAX_APPLICATION_NAME_SIZE);
        createInfo.applicationInfo.apiVersion = apiVersion;
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
        createInfo.enabledExtensionNames = enabledExtensions.data();
        XR_CHECK(xrCreateInstance(&createInfo, &instance));

        getMetalGraphicsRequirementsKHR =
            reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
                GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

        if (HasExtension(XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME))
        {
            setInputDeviceActiveEXT =
                reinterpret_cast<PFN_xrSetInputDeviceActiveEXT>(
                    GetProc(instance, "xrSetInputDeviceActiveEXT"));
            setInputDeviceStateBoolEXT =
                reinterpret_cast<PFN_xrSetInputDeviceStateBoolEXT>(
                    GetProc(instance, "xrSetInputDeviceStateBoolEXT"));
            setInputDeviceStateFloatEXT =
                reinterpret_cast<PFN_xrSetInputDeviceStateFloatEXT>(
                    GetProc(instance, "xrSetInputDeviceStateFloatEXT"));
            setInputDeviceStateVector2fEXT =
                reinterpret_cast<PFN_xrSetInputDeviceStateVector2fEXT>(
                    GetProc(instance, "xrSetInputDeviceStateVector2fEXT"));
            setInputDeviceLocationEXT =
                reinterpret_cast<PFN_xrSetInputDeviceLocationEXT>(
                    GetProc(instance, "xrSetInputDeviceLocationEXT"));
        }

        XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
        systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
        XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

        XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
        XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

        XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
        graphicsBinding.commandQueue = metalCommandQueue.Get();

        XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
        sessionCreateInfo.next = &graphicsBinding;
        sessionCreateInfo.systemId = systemId;
        XR_CHECK(xrCreateSession(instance, &sessionCreateInfo, &session));

        if (beginSession)
        {
            XrSessionBeginInfo beginInfo = {XR_TYPE_SESSION_BEGIN_INFO};
            beginInfo.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
            XR_CHECK(xrBeginSession(session, &beginInfo));

            XrReferenceSpaceCreateInfo referenceSpaceCreateInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
            referenceSpaceCreateInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
            referenceSpaceCreateInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
            XR_CHECK(xrCreateReferenceSpace(session, &referenceSpaceCreateInfo, &localSpace));
        }
    }

    ~RuntimeSessionContext()
    {
        if (localSpace != XR_NULL_HANDLE)
        {
            xrDestroySpace(localSpace);
        }
        if (session != XR_NULL_HANDLE)
        {
            xrDestroySession(session);
        }
        if (instance != XR_NULL_HANDLE)
        {
            xrDestroyInstance(instance);
        }
    }

    bool HasExtension(const char* extensionName) const
    {
        for (const char* enabledExtension : enabledExtensions)
        {
            if (std::strcmp(enabledExtension, extensionName) == 0)
            {
                return true;
            }
        }
        return false;
    }

    XrPath Path(const char* pathString) const
    {
        XrPath path = XR_NULL_PATH;
        XR_CHECK(xrStringToPath(instance, pathString, &path));
        return path;
    }

    std::vector<const char*> enabledExtensions;
    TestMetalCommandQueue metalCommandQueue;
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XrSession session = XR_NULL_HANDLE;
    XrSpace localSpace = XR_NULL_HANDLE;

    PFN_xrGetMetalGraphicsRequirementsKHR getMetalGraphicsRequirementsKHR = nullptr;
    PFN_xrSetInputDeviceActiveEXT setInputDeviceActiveEXT = nullptr;
    PFN_xrSetInputDeviceStateBoolEXT setInputDeviceStateBoolEXT = nullptr;
    PFN_xrSetInputDeviceStateFloatEXT setInputDeviceStateFloatEXT = nullptr;
    PFN_xrSetInputDeviceStateVector2fEXT setInputDeviceStateVector2fEXT = nullptr;
    PFN_xrSetInputDeviceLocationEXT setInputDeviceLocationEXT = nullptr;
};

class LoopbackTrackingPeer
{
public:
    explicit LoopbackTrackingPeer(bool tcp) : tcp_(tcp)
    {
        controlSocket_ = OpenSocket(oxr::protocol::CONTROL_PORT);
        trackingSocket_ = OpenSocket(oxr::protocol::TRACKING_PORT);
        if (tcp_)
        {
            oxr::protocol::TcpRecordHeader header = {};
            REQUIRE(ReadAll(&header, sizeof(header)));
            REQUIRE(header.magic == oxr::protocol::TCP_RECORD_MAGIC);
            REQUIRE(header.version == oxr::protocol::TCP_RECORD_VERSION);
            REQUIRE(header.type == oxr::protocol::TcpRecordType::ServerAnnounce);
            REQUIRE(header.payloadSize == sizeof(oxr::protocol::ServerAnnounce));
            oxr::protocol::ServerAnnounce announce = {};
            REQUIRE(ReadAll(&announce, sizeof(announce)));
        }

        oxr::protocol::ClientConnect connect = {};
        connect.type = oxr::protocol::MessageType::ClientConnect;
        connect.versionMajor = 1;
        connect.versionMinor = 2;
        connect.supportedCodecs = oxr::protocol::CLIENT_CODEC_CAPABILITY_H265 |
                                  oxr::protocol::CLIENT_CODEC_CAPABILITY_H264;
        connect.refreshRateHz = 90;
        std::strncpy(connect.deviceName, "Loopback tracking test", sizeof(connect.deviceName) - 1);
        Send(controlSocket_, oxr::protocol::TcpRecordType::ClientConnect, &connect, sizeof(connect));
    }

    ~LoopbackTrackingPeer()
    {
        for (int socket : {controlSocket_, trackingSocket_})
        {
            if (socket >= 0)
            {
                shutdown(socket, SHUT_RDWR);
                close(socket);
            }
        }
    }

    void SendTracking(oxr::protocol::TrackingPacket packet, size_t size)
    {
        REQUIRE(size <= sizeof(packet));
        packet.timestampNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        Send(trackingSocket_, oxr::protocol::TcpRecordType::Tracking, &packet, size);
    }

    // With the timestamp that the packet already has.
    void SendSample(const oxr::protocol::TrackingPacket& packet)
    {
        Send(trackingSocket_, oxr::protocol::TcpRecordType::Tracking, &packet, sizeof(packet));
    }

    void Disconnect()
    {
        const auto type = oxr::protocol::MessageType::ServerDisconnect;
        Send(controlSocket_, oxr::protocol::TcpRecordType::Disconnect,
             tcp_ ? nullptr : &type, tcp_ ? 0 : sizeof(type));
    }

    bool WaitForDisconnect()
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (std::chrono::steady_clock::now() < deadline)
        {
            if (!tcp_)
            {
                const auto type = oxr::protocol::MessageType::DiscoveryRequest;
                Send(controlSocket_, oxr::protocol::TcpRecordType::Control, &type, sizeof(type));
            }
            const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();
            pollfd descriptor = {controlSocket_, POLLIN, 0};
            const int ready = poll(&descriptor, 1, static_cast<int>(std::clamp<int64_t>(remaining, 0, 100)));
            if (ready < 0)
            {
                return false;
            }
            if (ready == 0)
            {
                continue;
            }
            std::array<uint8_t, sizeof(oxr::protocol::ServerAnnounce)> buffer = {};
            const ssize_t received = recv(controlSocket_, buffer.data(), buffer.size(), 0);
            if (tcp_)
            {
                return received == 0;
            }
            return received == static_cast<ssize_t>(buffer.size()) &&
                   buffer[0] == static_cast<uint8_t>(oxr::protocol::MessageType::ServerAnnounce);
        }
        return false;
    }

    bool ReadHaptics(oxr::protocol::HapticsCommand& command, std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline)
        {
            pollfd descriptor = {controlSocket_, POLLIN, 0};
            if (poll(&descriptor, 1, 10) <= 0)
            {
                continue;
            }
            std::array<uint8_t, 1024> payload = {};
            size_t size = 0;
            if (tcp_)
            {
                oxr::protocol::TcpRecordHeader header = {};
                if (!ReadAll(&header, sizeof(header)) || header.magic != oxr::protocol::TCP_RECORD_MAGIC ||
                    header.version != oxr::protocol::TCP_RECORD_VERSION || header.payloadSize > payload.size() ||
                    !ReadAll(payload.data(), header.payloadSize))
                {
                    return false;
                }
                if (header.type != oxr::protocol::TcpRecordType::Control)
                {
                    continue;
                }
                size = header.payloadSize;
            }
            else
            {
                const ssize_t received = recv(controlSocket_, payload.data(), payload.size(), 0);
                if (received <= 0)
                {
                    continue;
                }
                size = static_cast<size_t>(received);
            }
            if (size >= sizeof(command) &&
                payload[0] == static_cast<uint8_t>(oxr::protocol::ControlType::Haptics))
            {
                std::memcpy(&command, payload.data(), sizeof(command));
                return true;
            }
        }
        return false;
    }

private:
    int OpenSocket(uint16_t port)
    {
        const int socket = ::socket(AF_INET, tcp_ ? SOCK_STREAM : SOCK_DGRAM, 0);
        REQUIRE(socket >= 0);
        int enabled = 1;
        REQUIRE(setsockopt(socket, SOL_SOCKET, SO_NOSIGPIPE, &enabled, sizeof(enabled)) == 0);
        timeval timeout = {2, 0};
        REQUIRE(setsockopt(socket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
        REQUIRE(setsockopt(socket, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) == 0);
        sockaddr_in address = {};
        address.sin_len = sizeof(address);
        address.sin_family = AF_INET;
        address.sin_port = htons(port);
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        REQUIRE(connect(socket, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
        return socket;
    }

    bool ReadAll(void* data, size_t size)
    {
        auto* bytes = static_cast<uint8_t*>(data);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (size > 0 && std::chrono::steady_clock::now() < deadline)
        {
            const ssize_t received = recv(controlSocket_, bytes, size, 0);
            if (received <= 0)
            {
                return false;
            }
            bytes += received;
            size -= static_cast<size_t>(received);
        }
        return size == 0;
    }

    void Send(int socket, oxr::protocol::TcpRecordType type, const void* data, size_t size)
    {
        if (tcp_)
        {
            oxr::protocol::TcpRecordHeader header = {};
            header.type = type;
            header.payloadSize = static_cast<uint32_t>(size);
            REQUIRE(send(socket, &header, sizeof(header), 0) == sizeof(header));
        }
        if (size > 0)
        {
            REQUIRE(send(socket, data, size, 0) == static_cast<ssize_t>(size));
        }
    }

    bool tcp_;
    int controlSocket_ = -1;
    int trackingSocket_ = -1;
};

XrTime PumpTrackingFrame(XrSession session)
{
    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(session, nullptr));
    XrFrameEndInfo endInfo = {XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = frameState.predictedDisplayTime;
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    XR_CHECK(xrEndFrame(session, &endInfo));
    return frameState.predictedDisplayTime;
}

uint32_t CountStageChanges(const RuntimeSessionContext& context)
{
    uint32_t count = 0;
    XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
    XrResult result;
    while ((result = xrPollEvent(context.instance, &event)) == XR_SUCCESS)
    {
        if (event.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING)
        {
            const auto* change = reinterpret_cast<const XrEventDataReferenceSpaceChangePending*>(&event);
            CHECK(change->session == context.session);
            CHECK(change->changeTime > 0);
            CHECK(change->poseValid == XR_FALSE);
            if (change->referenceSpaceType == XR_REFERENCE_SPACE_TYPE_STAGE)
            {
                ++count;
            }
        }
        event = {XR_TYPE_EVENT_DATA_BUFFER};
    }
    REQUIRE(result == XR_EVENT_UNAVAILABLE);
    return count;
}

} // namespace

TEST_CASE("Loader-backed runtime exposes CTS-focused extensions", "[runtime][loader]")
{
    uint32_t extensionCount = 0;
    XR_CHECK(xrEnumerateInstanceExtensionProperties(nullptr, 0, &extensionCount, nullptr));
    REQUIRE(extensionCount >= 5);

    std::vector<XrExtensionProperties> properties(extensionCount, {XR_TYPE_EXTENSION_PROPERTIES});
    XR_CHECK(xrEnumerateInstanceExtensionProperties(nullptr, extensionCount, &extensionCount,
                                                    properties.data()));

    auto hasExtension = [&](const char* extensionName)
    {
        for (const auto& property : properties)
        {
            if (std::strcmp(property.extensionName, extensionName) == 0)
            {
                return true;
            }
        }
        return false;
    };

    CHECK(hasExtension(XR_KHR_METAL_ENABLE_EXTENSION_NAME));
    CHECK(hasExtension(UNITY_METAL_ENABLE_EXTENSION_ALIAS));
    CHECK(hasExtension(XR_EXT_LOCAL_FLOOR_EXTENSION_NAME));
    CHECK(hasExtension(XR_EXT_HAND_TRACKING_EXTENSION_NAME));
    CHECK(hasExtension(XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME));
    CHECK(hasExtension(XR_EXT_HAND_INTERACTION_EXTENSION_NAME));
    CHECK(hasExtension(XR_EXT_DEBUG_UTILS_EXTENSION_NAME));
#ifdef XR_META_touch_controller_plus
    CHECK(hasExtension(XR_META_TOUCH_CONTROLLER_PLUS_EXTENSION_NAME));
#endif
}

TEST_CASE("Loader-backed runtime reports configured product version", "[runtime][loader]")
{
    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_version_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrInstanceProperties properties = {XR_TYPE_INSTANCE_PROPERTIES};
    XR_CHECK(xrGetInstanceProperties(instance, &properties));
    CHECK(properties.runtimeVersion ==
          XR_MAKE_VERSION(OXRSYS_VERSION_MAJOR, OXRSYS_VERSION_MINOR, OXRSYS_VERSION_PATCH));
    CHECK(std::string(properties.runtimeName) == "OXRSys Runtime");

    xrDestroyInstance(instance);
}

TEST_CASE("Instance view and blend APIs reject missing output pointers", "[runtime][validation]")
{
    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_validation_tests",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    CHECK(xrEnumerateViewConfigurations(instance, systemId, 0, nullptr, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    uint32_t count = 0;
    CHECK(xrEnumerateViewConfigurations(instance, systemId, 1, &count, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    CHECK(xrGetViewConfigurationProperties(
              instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    CHECK(xrEnumerateViewConfigurationViews(
              instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, nullptr, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    CHECK(xrEnumerateViewConfigurationViews(
              instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 2, &count, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    CHECK(xrEnumerateEnvironmentBlendModes(
              instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, nullptr, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    CHECK(xrEnumerateEnvironmentBlendModes(
              instance, systemId, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 1, &count, nullptr) ==
          XR_ERROR_VALIDATION_FAILURE);

    xrDestroyInstance(instance);
}

TEST_CASE("Alpha blend modes are stable for an instance after config reload", "[runtime][passthrough]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeConfig(true, true);

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "stable_blend_modes_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    std::vector<XrEnvironmentBlendMode> modes = EnumerateBlendModes(instance, systemId);
    CHECK(std::find(modes.begin(), modes.end(),
                    XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND) != modes.end());

    WriteRuntimeConfig(false);
    modes = EnumerateBlendModes(instance, systemId);
    CHECK(std::find(modes.begin(), modes.end(),
                    XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND) != modes.end());

    xrDestroyInstance(instance);

    XrInstance nextInstance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &nextInstance));
    XR_CHECK(xrGetSystem(nextInstance, &systemGetInfo, &systemId));
    modes = EnumerateBlendModes(nextInstance, systemId);
    CHECK(std::find(modes.begin(), modes.end(),
                    XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND) == modes.end());

    xrDestroyInstance(nextInstance);
}

TEST_CASE("Passthrough underlay alone does not advertise alpha blend", "[runtime][passthrough]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeConfig(true, false);

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "passthrough_underlay_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    std::vector<XrEnvironmentBlendMode> modes = EnumerateBlendModes(instance, systemId);
    CHECK(std::find(modes.begin(), modes.end(),
                    XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND) == modes.end());

    xrDestroyInstance(instance);
}

TEST_CASE("Runtime accepts Unity metal extension alias", "[runtime][loader]")
{
    std::array<const char*, 2> enabledExtensions = {
        UNITY_METAL_ENABLE_EXTENSION_ALIAS,
        XR_EXT_HAND_INTERACTION_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "unity_alias_runtime_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    PFN_xrGetMetalGraphicsRequirementsKHR getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    xrDestroyInstance(instance);
}

TEST_CASE("Runtime exposes Unity metal graphics requirements alias", "[runtime][loader]")
{
    std::array<const char*, 1> enabledExtensions = {
        UNITY_METAL_ENABLE_EXTENSION_ALIAS,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "unity_alias_function_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    PFN_xrVoidFunction function = nullptr;
    XR_CHECK(xrGetInstanceProcAddr(instance, UNITY_METAL_GRAPHICS_REQUIREMENTS_FUNCTION_ALIAS, &function));
    REQUIRE(function != nullptr);

    auto getMetalGraphicsRequirementsKHRX2 =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(function);

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHRX2(instance, systemId, &graphicsRequirements));

    xrDestroyInstance(instance);
}

TEST_CASE("Runtime requires a non-null Metal command queue", "[runtime][loader]")
{
    std::array<const char*, 1> enabledExtensions = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "metal_null_queue_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    auto getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = nullptr;

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;
    sessionCreateInfo.systemId = systemId;

    XrSession session = XR_NULL_HANDLE;
    CHECK(xrCreateSession(instance, &sessionCreateInfo, &session) == XR_ERROR_VALIDATION_FAILURE);
    CHECK(session == XR_NULL_HANDLE);

    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Runtime requires Metal graphics requirements before session creation", "[runtime][loader]")
{
    std::array<const char*, 1> enabledExtensions = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "metal_requirements_before_session_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    TestMetalCommandQueue metalCommandQueue;
    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = metalCommandQueue.Get();

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;
    sessionCreateInfo.systemId = systemId;

    XrSession session = XR_NULL_HANDLE;
    CHECK(xrCreateSession(instance, &sessionCreateInfo, &session) ==
          XR_ERROR_GRAPHICS_REQUIREMENTS_CALL_MISSING);
    CHECK(session == XR_NULL_HANDLE);

    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Runtime validates the session system id before graphics checks", "[runtime][loader]")
{
    std::array<const char*, 1> enabledExtensions = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "session_system_id_validation_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    auto getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    TestMetalCommandQueue metalCommandQueue;
    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = metalCommandQueue.Get();

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;

    XrSession session = XR_NULL_HANDLE;

    sessionCreateInfo.systemId = XR_NULL_SYSTEM_ID;
    CHECK(xrCreateSession(instance, &sessionCreateInfo, &session) == XR_ERROR_SYSTEM_INVALID);
    CHECK(session == XR_NULL_HANDLE);

    sessionCreateInfo.systemId = systemId + 1;
    CHECK(xrCreateSession(instance, &sessionCreateInfo, &session) == XR_ERROR_SYSTEM_INVALID);
    CHECK(session == XR_NULL_HANDLE);

    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Runtime validates extension gating and path formatting", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    PFN_xrVoidFunction function = nullptr;
    CHECK(xrGetInstanceProcAddr(context.instance, "xrSetInputDeviceActiveEXT", &function) ==
          XR_ERROR_FUNCTION_UNSUPPORTED);
    CHECK(function == nullptr);
    CHECK(xrGetInstanceProcAddr(context.instance, "xrCreateDebugUtilsMessengerEXT", &function) ==
          XR_ERROR_FUNCTION_UNSUPPORTED);
    CHECK(function == nullptr);

    XrPath invalidPath = XR_NULL_PATH;
    CHECK(xrStringToPath(context.instance, "invalid_path", &invalidPath) ==
          XR_ERROR_PATH_FORMAT_INVALID);
    CHECK(xrStringToPath(context.instance, "/", &invalidPath) ==
          XR_ERROR_PATH_FORMAT_INVALID);
    CHECK(xrStringToPath(context.instance, "/../foo", &invalidPath) ==
          XR_ERROR_PATH_FORMAT_INVALID);
    CHECK(xrStringToPath(context.instance, "/.", &invalidPath) ==
          XR_ERROR_PATH_FORMAT_INVALID);

    XrSystemHandTrackingPropertiesEXT handTrackingProperties = {
        XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
    XrSystemProperties systemProperties = {XR_TYPE_SYSTEM_PROPERTIES};
    systemProperties.next = &handTrackingProperties;
    XR_CHECK(xrGetSystemProperties(context.instance, context.systemId, &systemProperties));
    CHECK(handTrackingProperties.supportsHandTracking == XR_FALSE);
}

TEST_CASE("Runtime gates xrLocateSpaces behind OpenXR 1.1", "[runtime][loader]")
{
    const char* enabledExtensions[] = {XR_KHR_METAL_ENABLE_EXTENSION_NAME};

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_api_version_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 57);
    createInfo.enabledExtensionCount = 1;
    createInfo.enabledExtensionNames = enabledExtensions;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    PFN_xrVoidFunction function = nullptr;
    CHECK(xrGetInstanceProcAddr(instance, "xrLocateSpaces", &function) ==
          XR_ERROR_FUNCTION_UNSUPPORTED);
    CHECK(function == nullptr);

    CHECK(xrGetInstanceProcAddr(instance, XR_LOCATE_SPACES_KHR_FUNCTION_ALIAS, &function) ==
          XR_ERROR_FUNCTION_UNSUPPORTED);
    CHECK(function == nullptr);

    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Runtime validates xrCreateInstance api version flags names and api layers", "[runtime][loader]")
{
    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "create_instance_validation_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    std::strncpy(createInfo.applicationInfo.engineName, "runtime_tests", XR_MAX_ENGINE_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));
    XR_CHECK(xrDestroyInstance(instance));

    createInfo.applicationInfo.apiVersion = 0;
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_API_VERSION_UNSUPPORTED);

    createInfo.applicationInfo.apiVersion = 1;
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_API_VERSION_UNSUPPORTED);

    createInfo.applicationInfo.apiVersion = XR_MAKE_VERSION(XR_VERSION_MAJOR(XR_CURRENT_API_VERSION) + 1, 0, 0);
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_API_VERSION_UNSUPPORTED);

    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.type = XR_TYPE_SYSTEM_GET_INFO;
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_VALIDATION_FAILURE);

    createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "create_instance_validation_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    std::strncpy(createInfo.applicationInfo.engineName, "runtime_tests", XR_MAX_ENGINE_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.createFlags = 0x42;
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_VALIDATION_FAILURE);

    createInfo.createFlags = 0;
    const char* fakeLayer = "nonexistent_api_layer";
    createInfo.enabledApiLayerCount = 1;
    createInfo.enabledApiLayerNames = &fakeLayer;
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_API_LAYER_NOT_PRESENT);

    createInfo.enabledApiLayerCount = 0;
    createInfo.enabledApiLayerNames = nullptr;
    createInfo.applicationInfo.applicationName[0] = '\0';
    CHECK(xrCreateInstance(&createInfo, &instance) == XR_ERROR_NAME_INVALID);
}

TEST_CASE("Runtime exposes xrLocateSpaces KHR alias for OpenXR 1.1", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME}, false);

    PFN_xrVoidFunction function = nullptr;
    XR_CHECK(xrGetInstanceProcAddr(context.instance, "xrLocateSpaces", &function));
    REQUIRE(function != nullptr);

    function = nullptr;
    XR_CHECK(xrGetInstanceProcAddr(context.instance, XR_LOCATE_SPACES_KHR_FUNCTION_ALIAS, &function));
    REQUIRE(function != nullptr);
}

TEST_CASE("Runtime enumerates and creates LOCAL_FLOOR reference spaces", "[runtime][spaces]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    uint32_t spaceCount = 0;
    XR_CHECK(xrEnumerateReferenceSpaces(context.session, 0, &spaceCount, nullptr));
    REQUIRE(spaceCount >= 4);

    std::vector<XrReferenceSpaceType> spaces(spaceCount);
    XR_CHECK(xrEnumerateReferenceSpaces(context.session, spaceCount, &spaceCount, spaces.data()));
    CHECK(std::find(spaces.begin(), spaces.end(), XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR) != spaces.end());

    XrReferenceSpaceCreateInfo createInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR;
    createInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};

    XrSpace localFloorSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &localFloorSpace));

    XrTime sampleTime = 1;
    XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
    XR_CHECK(xrLocateSpace(localFloorSpace, context.localSpace, sampleTime, &location));
    CHECK((location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0);
    CHECK((location.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0);
    CHECK_THAT(location.pose.position.x, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(location.pose.position.y, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(location.pose.position.z, WithinAbs(0.0f, 0.001f));

    XR_CHECK(xrDestroySpace(localFloorSpace));
}

TEST_CASE("Runtime hides LOCAL_FLOOR for OpenXR 1.0 instances", "[runtime][spaces]")
{
    const char* enabledExtensions[] = {XR_KHR_METAL_ENABLE_EXTENSION_NAME};

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_local_floor_1_0_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 57);
    createInfo.enabledExtensionCount = 1;
    createInfo.enabledExtensionNames = enabledExtensions;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    auto getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));
    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    TestMetalCommandQueue metalCommandQueue;
    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = metalCommandQueue.Get();

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;
    sessionCreateInfo.systemId = systemId;

    XrSession session = XR_NULL_HANDLE;
    XR_CHECK(xrCreateSession(instance, &sessionCreateInfo, &session));

    uint32_t spaceCount = 0;
    XR_CHECK(xrEnumerateReferenceSpaces(session, 0, &spaceCount, nullptr));
    std::vector<XrReferenceSpaceType> spaces(spaceCount);
    XR_CHECK(xrEnumerateReferenceSpaces(session, spaceCount, &spaceCount, spaces.data()));
    CHECK(std::find(spaces.begin(), spaces.end(), XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR) == spaces.end());

    XrReferenceSpaceCreateInfo referenceSpaceCreateInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    referenceSpaceCreateInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR;
    referenceSpaceCreateInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};

    XrSpace space = XR_NULL_HANDLE;
    CHECK(xrCreateReferenceSpace(session, &referenceSpaceCreateInfo, &space) ==
          XR_ERROR_REFERENCE_SPACE_UNSUPPORTED);
    CHECK(space == XR_NULL_HANDLE);

    XR_CHECK(xrDestroySession(session));
    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Runtime validates xrLocateSpaces count and velocity invariants", "[runtime][spaces]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrReferenceSpaceCreateInfo createInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    createInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};

    std::array<XrSpace, 2> spaces = {};
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &spaces[0]));
    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &spaces[1]));

    std::array<XrSpaceLocationData, 2> locationData = {};
    XrSpaceLocations spaceLocations = {XR_TYPE_SPACE_LOCATIONS};
    spaceLocations.locationCount = static_cast<uint32_t>(locationData.size());
    spaceLocations.locations = locationData.data();

    XrSpacesLocateInfo locateInfo = {XR_TYPE_SPACES_LOCATE_INFO};
    locateInfo.baseSpace = context.localSpace;
    locateInfo.time = 1;
    locateInfo.spaceCount = 0;
    locateInfo.spaces = spaces.data();

    CHECK(xrLocateSpaces(context.session, &locateInfo, &spaceLocations) == XR_ERROR_VALIDATION_FAILURE);

    locateInfo.spaceCount = static_cast<uint32_t>(spaces.size());
    spaceLocations.locationCount = static_cast<uint32_t>(locationData.size()) - 1;
    CHECK(xrLocateSpaces(context.session, &locateInfo, &spaceLocations) == XR_ERROR_VALIDATION_FAILURE);

    spaceLocations.locationCount = static_cast<uint32_t>(locationData.size());
    XrSpaceVelocities velocities = {XR_TYPE_SPACE_VELOCITIES};
    std::array<XrSpaceVelocityData, 2> velocityData = {};
    velocities.velocityCount = static_cast<uint32_t>(velocityData.size()) - 1;
    velocities.velocities = velocityData.data();
    spaceLocations.next = &velocities;

    CHECK(xrLocateSpaces(context.session, &locateInfo, &spaceLocations) == XR_ERROR_VALIDATION_FAILURE);

    velocities.velocityCount = static_cast<uint32_t>(velocityData.size());
    XR_CHECK(xrLocateSpaces(context.session, &locateInfo, &spaceLocations));
    for (size_t i = 0; i < spaces.size(); ++i)
    {
        XrSpaceVelocity velocity = {XR_TYPE_SPACE_VELOCITY};
        XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION, &velocity};
        XR_CHECK(xrLocateSpace(spaces[i], context.localSpace, locateInfo.time, &location));
        CHECK(velocity.velocityFlags ==
              (XR_SPACE_VELOCITY_LINEAR_VALID_BIT | XR_SPACE_VELOCITY_ANGULAR_VALID_BIT));
        CHECK(velocity.linearVelocity.x == 0.0f);
        CHECK(velocity.linearVelocity.y == 0.0f);
        CHECK(velocity.linearVelocity.z == 0.0f);
        CHECK(velocity.angularVelocity.x == 0.0f);
        CHECK(velocity.angularVelocity.y == 0.0f);
        CHECK(velocity.angularVelocity.z == 0.0f);
        CHECK(velocityData[i].velocityFlags == velocity.velocityFlags);
        CHECK(locationData[i].locationFlags == location.locationFlags);
    }

    XR_CHECK(xrDestroySpace(spaces[1]));
    XR_CHECK(xrDestroySpace(spaces[0]));
}

// Spaces of one reference space type move together, so their relative velocity is known and zero
// even without a tracking connection, which leaves the head's own velocity unknown. The CTS locates
// VIEW spaces in a VIEW space this way ("space velocities valid inputs").
TEST_CASE("Spaces of one reference space type have a known zero relative velocity", "[runtime][spaces]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrReferenceSpaceCreateInfo createInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    createInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    std::array<XrSpace, 2> viewSpaces = {};
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &viewSpaces[0]));
    createInfo.poseInReferenceSpace.position = {0.1f, -0.2f, 0.3f};
    createInfo.poseInReferenceSpace.orientation = {0.0f, 0.70710678f, 0.0f, 0.70710678f};
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &viewSpaces[1]));

    const auto checkAtRest = [](XrSpaceVelocityFlags flags, const XrVector3f& linear, const XrVector3f& angular) {
        CHECK(flags == (XR_SPACE_VELOCITY_LINEAR_VALID_BIT | XR_SPACE_VELOCITY_ANGULAR_VALID_BIT));
        CHECK(linear.x == 0.0f);
        CHECK(linear.y == 0.0f);
        CHECK(linear.z == 0.0f);
        CHECK(angular.x == 0.0f);
        CHECK(angular.y == 0.0f);
        CHECK(angular.z == 0.0f);
    };

    std::array<XrSpaceLocationData, 2> locationData = {};
    std::array<XrSpaceVelocityData, 2> velocityData = {};
    XrSpaceVelocities velocities = {XR_TYPE_SPACE_VELOCITIES};
    velocities.velocityCount = static_cast<uint32_t>(velocityData.size());
    velocities.velocities = velocityData.data();
    XrSpaceLocations locations = {XR_TYPE_SPACE_LOCATIONS, &velocities};
    locations.locationCount = static_cast<uint32_t>(locationData.size());
    locations.locations = locationData.data();
    XrSpacesLocateInfo locateInfo = {XR_TYPE_SPACES_LOCATE_INFO};
    locateInfo.baseSpace = viewSpaces[1];
    locateInfo.time = 1;
    locateInfo.spaceCount = static_cast<uint32_t>(viewSpaces.size());
    locateInfo.spaces = viewSpaces.data();
    XR_CHECK(xrLocateSpaces(context.session, &locateInfo, &locations));
    for (const XrSpaceVelocityData& data : velocityData)
    {
        checkAtRest(data.velocityFlags, data.linearVelocity, data.angularVelocity);
    }

    XrSpaceVelocity velocity = {XR_TYPE_SPACE_VELOCITY};
    XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION, &velocity};
    XR_CHECK(xrLocateSpace(viewSpaces[1], viewSpaces[0], locateInfo.time, &location));
    checkAtRest(velocity.velocityFlags, velocity.linearVelocity, velocity.angularVelocity);

    XR_CHECK(xrDestroySpace(viewSpaces[1]));
    XR_CHECK(xrDestroySpace(viewSpaces[0]));
}

TEST_CASE("Loopback tracking reaches OpenXR velocities and STAGE bounds", "[runtime][tracking][loopback]")
{
    const bool tcp = GENERATE(false, true);
    CAPTURE(tcp);

    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig(tcp ? "usb_adb" : "wifi");

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrReferenceSpaceCreateInfo createInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    createInfo.poseInReferenceSpace.orientation.w = 1.0f;
    XrSpace viewSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &viewSpace));

    createInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
    XrSpace stageSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &stageSpace));

    XrExtent2Df bounds = {123.0f, 456.0f};
    CHECK(xrGetReferenceSpaceBoundsRect(context.session, XR_REFERENCE_SPACE_TYPE_STAGE, &bounds) ==
          XR_SPACE_BOUNDS_UNAVAILABLE);
    CHECK(bounds.width == 0.0f);
    CHECK(bounds.height == 0.0f);
    XrSpaceVelocity velocity = {XR_TYPE_SPACE_VELOCITY};
    XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION, &velocity};
    XR_CHECK(xrLocateSpace(viewSpace, stageSpace, 1, &location));
    CHECK(velocity.velocityFlags == 0);
    CHECK(CountStageChanges(context) == 0);

    LoopbackTrackingPeer peer(tcp);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    packet.headPosition[1] = 1.6f;
    packet.headLinearVelocity[0] = 1.0f;
    packet.headLinearVelocity[1] = -2.0f;
    packet.headLinearVelocity[2] = 3.0f;
    packet.headAngularVelocity[0] = 0.5f;
    packet.headAngularVelocity[1] = 0.25f;
    packet.headAngularVelocity[2] = -0.75f;
    packet.stageBoundsWidth = 2.0f;
    packet.stageBoundsHeight = 3.0f;
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_HEAD_LINEAR_VELOCITY_VALID |
                           oxr::protocol::TRACKING_FLAG_HEAD_ANGULAR_VELOCITY_VALID |
                           oxr::protocol::TRACKING_FLAG_STAGE_BOUNDS_VALID;
    const XrSpaceVelocityFlags validVelocity =
        XR_SPACE_VELOCITY_LINEAR_VALID_BIT | XR_SPACE_VELOCITY_ANGULAR_VALID_BIT;
    XrTime sampleTime = 1;
    XrResult boundsResult = XR_SPACE_BOUNDS_UNAVAILABLE;

    auto readTracking = [&] {
        sampleTime = PumpTrackingFrame(context.session);
        XR_CHECK(xrLocateSpace(viewSpace, stageSpace, sampleTime, &location));
        boundsResult = xrGetReferenceSpaceBoundsRect(context.session, XR_REFERENCE_SPACE_TYPE_STAGE, &bounds);
    };
    auto waitForPacket = [&](size_t size, auto matches) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        do
        {
            peer.SendTracking(packet, size);
            readTracking();
            if (matches())
            {
                return true;
            }
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    };

    REQUIRE(waitForPacket(sizeof(packet), [&] {
        return velocity.velocityFlags == validVelocity && velocity.linearVelocity.x == 1.0f &&
               boundsResult == XR_SUCCESS && bounds.width == 2.0f && bounds.height == 3.0f;
    }));
    CHECK_THAT(velocity.linearVelocity.y, WithinAbs(-2.0f, 0.0001f));
    CHECK_THAT(velocity.linearVelocity.z, WithinAbs(3.0f, 0.0001f));
    CHECK_THAT(velocity.angularVelocity.x, WithinAbs(0.5f, 0.0001f));
    CHECK_THAT(velocity.angularVelocity.y, WithinAbs(0.25f, 0.0001f));
    CHECK_THAT(velocity.angularVelocity.z, WithinAbs(-0.75f, 0.0001f));
    CHECK(CountStageChanges(context) == 1);

    std::array<XrSpace, 2> spaces = {viewSpace, stageSpace};
    std::array<XrSpaceLocationData, 2> locationData = {};
    std::array<XrSpaceVelocityData, 2> velocityData = {};
    XrSpaceVelocities velocities = {XR_TYPE_SPACE_VELOCITIES};
    velocities.velocityCount = static_cast<uint32_t>(velocityData.size());
    velocities.velocities = velocityData.data();
    XrSpaceLocations locations = {XR_TYPE_SPACE_LOCATIONS, &velocities};
    locations.locationCount = static_cast<uint32_t>(locationData.size());
    locations.locations = locationData.data();
    XrSpacesLocateInfo locateInfo = {XR_TYPE_SPACES_LOCATE_INFO};
    locateInfo.baseSpace = stageSpace;
    locateInfo.time = sampleTime;
    locateInfo.spaceCount = static_cast<uint32_t>(spaces.size());
    locateInfo.spaces = spaces.data();
    XR_CHECK(xrLocateSpaces(context.session, &locateInfo, &locations));
    for (size_t i = 0; i < spaces.size(); ++i)
    {
        XrSpaceVelocity singleVelocity = {XR_TYPE_SPACE_VELOCITY};
        XrSpaceLocation singleLocation = {XR_TYPE_SPACE_LOCATION, &singleVelocity};
        XR_CHECK(xrLocateSpace(spaces[i], stageSpace, sampleTime, &singleLocation));
        CHECK(velocityData[i].velocityFlags == singleVelocity.velocityFlags);
        CHECK(velocityData[i].linearVelocity.x == singleVelocity.linearVelocity.x);
        CHECK(velocityData[i].linearVelocity.y == singleVelocity.linearVelocity.y);
        CHECK(velocityData[i].linearVelocity.z == singleVelocity.linearVelocity.z);
        CHECK(velocityData[i].angularVelocity.x == singleVelocity.angularVelocity.x);
        CHECK(velocityData[i].angularVelocity.y == singleVelocity.angularVelocity.y);
        CHECK(velocityData[i].angularVelocity.z == singleVelocity.angularVelocity.z);
        CHECK(locationData[i].locationFlags == singleLocation.locationFlags);
    }

    std::fill(std::begin(packet.headLinearVelocity), std::end(packet.headLinearVelocity), 0.0f);
    std::fill(std::begin(packet.headAngularVelocity), std::end(packet.headAngularVelocity), 0.0f);
    REQUIRE(waitForPacket(sizeof(packet), [&] {
        return velocity.velocityFlags == validVelocity && velocity.linearVelocity.x == 0.0f &&
               velocity.linearVelocity.y == 0.0f && velocity.linearVelocity.z == 0.0f &&
               velocity.angularVelocity.x == 0.0f && velocity.angularVelocity.y == 0.0f &&
               velocity.angularVelocity.z == 0.0f;
    }));
    CHECK(CountStageChanges(context) == 0);

    packet.stageBoundsWidth = 4.5f;
    packet.stageBoundsHeight = 1.75f;
    REQUIRE(waitForPacket(sizeof(packet), [&] {
        return boundsResult == XR_SUCCESS && bounds.width == 4.5f && bounds.height == 1.75f;
    }));
    CHECK(CountStageChanges(context) == 1);

    packet.trackingFlags &= ~oxr::protocol::TRACKING_FLAG_STAGE_BOUNDS_VALID;
    REQUIRE(waitForPacket(sizeof(packet), [&] {
        return boundsResult == XR_SPACE_BOUNDS_UNAVAILABLE && bounds.width == 0.0f && bounds.height == 0.0f;
    }));
    CHECK(CountStageChanges(context) == 1);

    packet.trackingFlags |= oxr::protocol::TRACKING_FLAG_STAGE_BOUNDS_VALID;
    for (size_t size : {oxr::protocol::TRACKING_PACKET_BASE_SIZE,
                        offsetof(oxr::protocol::TrackingPacket, stageBoundsWidth)})
    {
        CAPTURE(tcp, size);
        packet.headLinearVelocity[0] += 1.0f;
        REQUIRE(waitForPacket(size, [&] {
            return velocity.velocityFlags == validVelocity &&
                   velocity.linearVelocity.x == packet.headLinearVelocity[0] &&
                   boundsResult == XR_SPACE_BOUNDS_UNAVAILABLE;
        }));
        CHECK(bounds.width == 0.0f);
        CHECK(bounds.height == 0.0f);
        CHECK(CountStageChanges(context) == 0);
    }

    REQUIRE(waitForPacket(sizeof(packet), [&] { return boundsResult == XR_SUCCESS; }));
    CHECK(CountStageChanges(context) == 1);
    peer.Disconnect();
    REQUIRE(peer.WaitForDisconnect());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    do
    {
        boundsResult = xrGetReferenceSpaceBoundsRect(context.session, XR_REFERENCE_SPACE_TYPE_STAGE, &bounds);
        XR_CHECK(xrLocateSpace(viewSpace, stageSpace, sampleTime, &location));
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while ((boundsResult != XR_SPACE_BOUNDS_UNAVAILABLE || velocity.velocityFlags != 0) &&
             std::chrono::steady_clock::now() < deadline);
    CHECK(boundsResult == XR_SPACE_BOUNDS_UNAVAILABLE);
    CHECK(bounds.width == 0.0f);
    CHECK(bounds.height == 0.0f);
    CHECK(velocity.velocityFlags == 0);
    CHECK(CountStageChanges(context) == 1);

    if (!tcp)
    {
        for (int i = 0; i < 10; ++i)
        {
            peer.SendTracking(packet, sizeof(packet));
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            XR_CHECK(xrLocateSpace(viewSpace, stageSpace, sampleTime, &location));
            CHECK(velocity.velocityFlags == 0);
            CHECK(xrGetReferenceSpaceBoundsRect(context.session, XR_REFERENCE_SPACE_TYPE_STAGE, &bounds) ==
                  XR_SPACE_BOUNDS_UNAVAILABLE);
        }
        CHECK(CountStageChanges(context) == 0);
    }

    XR_CHECK(xrDestroySpace(stageSpace));
    XR_CHECK(xrDestroySpace(viewSpace));
}

TEST_CASE("Runtime stringifies OpenXR result and structure enums", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    char resultBuffer[XR_MAX_RESULT_STRING_SIZE] = {};
    char structureBuffer[XR_MAX_STRUCTURE_NAME_SIZE] = {};

    XR_CHECK(xrResultToString(context.instance, XR_ERROR_HANDLE_INVALID, resultBuffer));
    CHECK(std::string(resultBuffer) == "XR_ERROR_HANDLE_INVALID");

    XR_CHECK(xrResultToString(context.instance, static_cast<XrResult>(0x7ffffffe), resultBuffer));
    CHECK(std::string(resultBuffer) == "XR_UNKNOWN_SUCCESS_2147483646");

    XR_CHECK(xrStructureTypeToString(context.instance, XR_TYPE_FRAME_END_INFO, structureBuffer));
    CHECK(std::string(structureBuffer) == "XR_TYPE_FRAME_END_INFO");

    XR_CHECK(xrStructureTypeToString(context.instance, static_cast<XrStructureType>(0x7ffffffe), structureBuffer));
    CHECK(std::string(structureBuffer) == "XR_UNKNOWN_STRUCTURE_TYPE_2147483646");
}

TEST_CASE("Debug utils messenger callbacks work from instance create and explicit creation", "[runtime][loader]")
{
    uint32_t callbackCount = 0;

    XrDebugUtilsMessengerCreateInfoEXT chainedCreateInfo = {XR_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    chainedCreateInfo.messageSeverities = XR_DEBUG_UTILS_MESSAGE_SEVERITY_INFO_BIT_EXT;
    chainedCreateInfo.messageTypes = XR_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT;
    chainedCreateInfo.userCallback = CountingDebugUtilsCallback;
    chainedCreateInfo.userData = &callbackCount;

    std::array<const char*, 2> enabledExtensions = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_DEBUG_UTILS_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    createInfo.next = &chainedCreateInfo;
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_debug_utils_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExtensions.size());
    createInfo.enabledExtensionNames = enabledExtensions.data();

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    auto createMessenger = reinterpret_cast<PFN_xrCreateDebugUtilsMessengerEXT>(
        GetProc(instance, "xrCreateDebugUtilsMessengerEXT"));
    auto destroyMessenger = reinterpret_cast<PFN_xrDestroyDebugUtilsMessengerEXT>(
        GetProc(instance, "xrDestroyDebugUtilsMessengerEXT"));
    auto submitMessage = reinterpret_cast<PFN_xrSubmitDebugUtilsMessageEXT>(
        GetProc(instance, "xrSubmitDebugUtilsMessageEXT"));
    auto setObjectName = reinterpret_cast<PFN_xrSetDebugUtilsObjectNameEXT>(
        GetProc(instance, "xrSetDebugUtilsObjectNameEXT"));

    XrDebugUtilsMessengerEXT messenger = XR_NULL_HANDLE;
    XR_CHECK(createMessenger(instance, &chainedCreateInfo, &messenger));

    XrDebugUtilsObjectNameInfoEXT objectNameInfo = {XR_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT};
    objectNameInfo.objectType = XR_OBJECT_TYPE_INSTANCE;
    objectNameInfo.objectHandle = reinterpret_cast<uint64_t>(instance);
    objectNameInfo.objectName = "runtime-test-instance";
    XR_CHECK(setObjectName(instance, &objectNameInfo));

    XrDebugUtilsMessengerCallbackDataEXT callbackData = {XR_TYPE_DEBUG_UTILS_MESSENGER_CALLBACK_DATA_EXT};
    callbackData.messageId = "runtime-test";
    callbackData.functionName = "xrSubmitDebugUtilsMessageEXT";
    callbackData.message = "Debug utils callback";
    XR_CHECK(submitMessage(instance,
                           XR_DEBUG_UTILS_MESSAGE_SEVERITY_INFO_BIT_EXT,
                           XR_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT,
                           &callbackData));
    CHECK(callbackCount == 2);

    XR_CHECK(destroyMessenger(messenger));
    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Debug utils resolves object names and session labels", "[runtime][loader]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_DEBUG_UTILS_EXTENSION_NAME,
    });

    auto createMessenger = reinterpret_cast<PFN_xrCreateDebugUtilsMessengerEXT>(
        GetProc(context.instance, "xrCreateDebugUtilsMessengerEXT"));
    auto destroyMessenger = reinterpret_cast<PFN_xrDestroyDebugUtilsMessengerEXT>(
        GetProc(context.instance, "xrDestroyDebugUtilsMessengerEXT"));
    auto submitMessage = reinterpret_cast<PFN_xrSubmitDebugUtilsMessageEXT>(
        GetProc(context.instance, "xrSubmitDebugUtilsMessageEXT"));
    auto setObjectName = reinterpret_cast<PFN_xrSetDebugUtilsObjectNameEXT>(
        GetProc(context.instance, "xrSetDebugUtilsObjectNameEXT"));
    auto beginLabelRegion = reinterpret_cast<PFN_xrSessionBeginDebugUtilsLabelRegionEXT>(
        GetProc(context.instance, "xrSessionBeginDebugUtilsLabelRegionEXT"));
    auto endLabelRegion = reinterpret_cast<PFN_xrSessionEndDebugUtilsLabelRegionEXT>(
        GetProc(context.instance, "xrSessionEndDebugUtilsLabelRegionEXT"));
    auto insertLabel = reinterpret_cast<PFN_xrSessionInsertDebugUtilsLabelEXT>(
        GetProc(context.instance, "xrSessionInsertDebugUtilsLabelEXT"));

    CapturedDebugUtilsMessage capturedMessage;

    XrDebugUtilsMessengerCreateInfoEXT createInfo = {XR_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    createInfo.messageSeverities = XR_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT;
    createInfo.messageTypes = XR_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    createInfo.userCallback = CaptureDebugUtilsCallback;
    createInfo.userData = &capturedMessage;

    XrDebugUtilsMessengerEXT messenger = XR_NULL_HANDLE;
    XR_CHECK(createMessenger(context.instance, &createInfo, &messenger));

    XrDebugUtilsObjectNameInfoEXT instanceNameInfo = {XR_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT};
    instanceNameInfo.objectType = XR_OBJECT_TYPE_INSTANCE;
    instanceNameInfo.objectHandle = reinterpret_cast<uint64_t>(context.instance);
    instanceNameInfo.objectName = "My Instance Obj";
    XR_CHECK(setObjectName(context.instance, &instanceNameInfo));

    XrDebugUtilsLabelEXT label = {XR_TYPE_DEBUG_UTILS_LABEL_EXT};
    label.labelName = "First individual label";
    XR_CHECK(insertLabel(context.session, &label));

    std::array<XrDebugUtilsObjectNameInfoEXT, 2> objects = {{
        {XR_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT},
        {XR_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT},
    }};
    objects[0].objectType = XR_OBJECT_TYPE_INSTANCE;
    objects[0].objectHandle = reinterpret_cast<uint64_t>(context.instance);
    objects[0].objectName = "Not my instance";
    objects[1].objectType = XR_OBJECT_TYPE_SESSION;
    objects[1].objectHandle = reinterpret_cast<uint64_t>(context.session);
    objects[1].objectName = "My Session Obj";

    XrDebugUtilsMessengerCallbackDataEXT callbackData = {XR_TYPE_DEBUG_UTILS_MESSENGER_CALLBACK_DATA_EXT};
    callbackData.messageId = "debug-utils-first";
    callbackData.functionName = "xrSubmitDebugUtilsMessageEXT";
    callbackData.message = "Debug utils session label test";
    callbackData.objectCount = static_cast<uint32_t>(objects.size());
    callbackData.objects = objects.data();

    XR_CHECK(submitMessage(context.instance,
                           XR_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT,
                           XR_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT,
                           &callbackData));
    REQUIRE(capturedMessage.objectNames.size() == 2);
    CHECK(capturedMessage.objectNames[0] == "My Instance Obj");
    CHECK(capturedMessage.objectNames[1] == "My Session Obj");
    REQUIRE(capturedMessage.sessionLabels.size() == 1);
    CHECK(capturedMessage.sessionLabels[0] == "First individual label");

    label.labelName = "Region label";
    XR_CHECK(beginLabelRegion(context.session, &label));

    callbackData.messageId = "debug-utils-region";
    XR_CHECK(submitMessage(context.instance,
                           XR_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT,
                           XR_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT,
                           &callbackData));
    REQUIRE(capturedMessage.sessionLabels.size() == 1);
    CHECK(capturedMessage.sessionLabels[0] == "Region label");

    XR_CHECK(endLabelRegion(context.session));
    callbackData.messageId = "debug-utils-none";
    XR_CHECK(submitMessage(context.instance,
                           XR_DEBUG_UTILS_MESSAGE_SEVERITY_VERBOSE_BIT_EXT,
                           XR_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT,
                           &callbackData));
    CHECK(capturedMessage.sessionLabels.empty());

    XR_CHECK(destroyMessenger(messenger));
}

TEST_CASE("BeginSession rejects unsupported view configuration types", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME}, false);

    XrSessionBeginInfo beginInfo = {XR_TYPE_SESSION_BEGIN_INFO};
    beginInfo.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO;
    CHECK(xrBeginSession(context.session, &beginInfo) == XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED);
}

// OpenComposite (Arizona Sunshine) begins a session, then requests exit and only pumps events,
// never running a frame. Exit must still reach STOPPING, or the app waits out its timeout.
TEST_CASE("RequestExitSession reaches STOPPING without a frame loop", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    auto drainStates = [&]() {
        std::vector<XrSessionState> states;
        XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
        {
            if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
            {
                states.push_back(reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state);
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
        return states;
    };

    drainStates();
    XR_CHECK(xrRequestExitSession(context.session));
    std::vector<XrSessionState> states = drainStates();
    REQUIRE_FALSE(states.empty());
    CHECK(states.back() == XR_SESSION_STATE_STOPPING);

    XR_CHECK(xrEndSession(context.session));
    states = drainStates();
    REQUIRE_FALSE(states.empty());
    CHECK(states.back() == XR_SESSION_STATE_EXITING);
}

// Blender's VR session stops rendering as soon as it requests exit and then only pumps events while
// it waits for STOPPING. A session that already ran its frame loop must still reach STOPPING, or the
// app keeps the old session alive and its next xrCreateSession fails with XR_ERROR_LIMIT_REACHED.
TEST_CASE("RequestExitSession reaches STOPPING after the frame loop stops", "[runtime][loader]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrSessionState lastState = XR_SESSION_STATE_UNKNOWN;
    auto drainStates = [&]() {
        XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
        {
            if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
            {
                lastState = reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state;
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
    };

    for (int frame = 0; frame < 8 && lastState != XR_SESSION_STATE_FOCUSED; ++frame)
    {
        PumpTrackingFrame(context.session);
        drainStates();
    }
    REQUIRE(lastState == XR_SESSION_STATE_FOCUSED);

    XR_CHECK(xrRequestExitSession(context.session));
    drainStates();
    REQUIRE(lastState == XR_SESSION_STATE_STOPPING);

    XR_CHECK(xrEndSession(context.session));
    drainStates();
    CHECK(lastState == XR_SESSION_STATE_EXITING);
}

// The session runs until xrEndSession, STOPPING included. An exit request before the first frame
// queues SYNCHRONIZED and STOPPING at once, so an app that handles one event per frame, as the CTS
// does, submits a frame for SYNCHRONIZED after the session has reached STOPPING.
TEST_CASE("Frame calls keep working in STOPPING until xrEndSession", "[runtime][frame]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XR_CHECK(xrRequestExitSession(context.session));

    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    CHECK(xrWaitFrame(context.session, nullptr, &frameState) == XR_SUCCESS);
    CHECK(xrBeginFrame(context.session, nullptr) == XR_SUCCESS);
    XrFrameEndInfo endInfo = {XR_TYPE_FRAME_END_INFO};
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    endInfo.displayTime = frameState.predictedDisplayTime;
    CHECK(xrEndFrame(context.session, &endInfo) == XR_SUCCESS);

    // The frame does not move the session out of STOPPING, so it ends; after that it no longer runs.
    XR_CHECK(xrEndSession(context.session));
    CHECK(xrWaitFrame(context.session, nullptr, &frameState) == XR_ERROR_SESSION_NOT_RUNNING);
    CHECK(xrBeginFrame(context.session, nullptr) == XR_ERROR_SESSION_NOT_RUNNING);
    CHECK(xrEndFrame(context.session, &endInfo) == XR_ERROR_SESSION_NOT_RUNNING);
}

TEST_CASE("DestroySession tolerates active frame loop resources", "[runtime][loader]")
{
    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_destroy_session_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    const char* enabledExtensions[] = {XR_KHR_METAL_ENABLE_EXTENSION_NAME};
    createInfo.enabledExtensionCount = 1;
    createInfo.enabledExtensionNames = enabledExtensions;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    auto getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    TestMetalCommandQueue metalCommandQueue;
    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = metalCommandQueue.Get();

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;
    sessionCreateInfo.systemId = systemId;

    XrSession session = XR_NULL_HANDLE;
    XR_CHECK(xrCreateSession(instance, &sessionCreateInfo, &session));

    XrSessionBeginInfo beginInfo = {XR_TYPE_SESSION_BEGIN_INFO};
    beginInfo.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    XR_CHECK(xrBeginSession(session, &beginInfo));

    int64_t format = SelectColorSwapchainFormat(session);
    XrSwapchain swapchain = CreateColorSwapchain(session, format);
    REQUIRE(swapchain != XR_NULL_HANDLE);

    XrReferenceSpaceCreateInfo spaceCreateInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    spaceCreateInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    spaceCreateInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};

    XrSpace space = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(session, &spaceCreateInfo, &space));
    REQUIRE(space != XR_NULL_HANDLE);

    XR_CHECK(xrDestroySession(session));
    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("DestroyInstance tolerates active session resources", "[runtime][loader]")
{
    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_destroy_instance_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;

    const char* enabledExtensions[] = {XR_KHR_METAL_ENABLE_EXTENSION_NAME};
    createInfo.enabledExtensionCount = 1;
    createInfo.enabledExtensionNames = enabledExtensions;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));

    auto getMetalGraphicsRequirementsKHR =
        reinterpret_cast<PFN_xrGetMetalGraphicsRequirementsKHR>(
            GetProc(instance, "xrGetMetalGraphicsRequirementsKHR"));

    XrSystemGetInfo systemGetInfo = {XR_TYPE_SYSTEM_GET_INFO};
    systemGetInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;

    XrSystemId systemId = XR_NULL_SYSTEM_ID;
    XR_CHECK(xrGetSystem(instance, &systemGetInfo, &systemId));

    XrGraphicsRequirementsMetalKHR graphicsRequirements = {XR_TYPE_GRAPHICS_REQUIREMENTS_METAL_KHR};
    XR_CHECK(getMetalGraphicsRequirementsKHR(instance, systemId, &graphicsRequirements));

    TestMetalCommandQueue metalCommandQueue;
    XrGraphicsBindingMetalKHR graphicsBinding = {XR_TYPE_GRAPHICS_BINDING_METAL_KHR};
    graphicsBinding.commandQueue = metalCommandQueue.Get();

    XrSessionCreateInfo sessionCreateInfo = {XR_TYPE_SESSION_CREATE_INFO};
    sessionCreateInfo.next = &graphicsBinding;
    sessionCreateInfo.systemId = systemId;

    XrSession session = XR_NULL_HANDLE;
    XR_CHECK(xrCreateSession(instance, &sessionCreateInfo, &session));

    XrSessionBeginInfo beginInfo = {XR_TYPE_SESSION_BEGIN_INFO};
    beginInfo.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    XR_CHECK(xrBeginSession(session, &beginInfo));

    int64_t format = SelectColorSwapchainFormat(session);
    XrSwapchain swapchain = CreateColorSwapchain(session, format);
    REQUIRE(swapchain != XR_NULL_HANDLE);

    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("Conformance automation drives Khronos simple controller actions", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
#ifdef XR_META_touch_controller_plus
        XR_META_TOUCH_CONTROLLER_PLUS_EXTENSION_NAME,
#endif
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath simpleControllerPath = context.Path("/interaction_profiles/khr/simple_controller");
    XrPath selectClickPath = context.Path("/user/hand/left/input/select/click");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "simple", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Simple", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction selectAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
    actionCreateInfo.countSubactionPaths = 1;
    actionCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(actionCreateInfo.actionName, "select", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Select", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &selectAction));

    XrActionSuggestedBinding suggestedBinding = {selectAction, selectClickPath};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = simpleControllerPath;
    suggestedBindings.suggestedBindings = &suggestedBinding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, simpleControllerPath, leftHandPath, XR_TRUE));
    XR_CHECK(context.setInputDeviceStateBoolEXT(context.session, leftHandPath,
                                                context.Path("/input/select/click"), XR_TRUE));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
    XR_CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath, &interactionProfileState));
    CHECK(interactionProfileState.interactionProfile == simpleControllerPath);

    XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = selectAction;
    getInfo.subactionPath = leftHandPath;
    XrActionStateBoolean boolState = {XR_TYPE_ACTION_STATE_BOOLEAN};
    XR_CHECK(xrGetActionStateBoolean(context.session, &getInfo, &boolState));
    CHECK(boolState.isActive == XR_TRUE);
    CHECK(boolState.currentState == XR_TRUE);

    uint32_t sourceCount = 0;
    XrBoundSourcesForActionEnumerateInfo enumerateInfo = {
        XR_TYPE_BOUND_SOURCES_FOR_ACTION_ENUMERATE_INFO};
    enumerateInfo.action = selectAction;
    XR_CHECK(xrEnumerateBoundSourcesForAction(context.session, &enumerateInfo, 0, &sourceCount, nullptr));
    REQUIRE(sourceCount == 1);

    std::array<XrPath, 1> sources = {};
    XR_CHECK(xrEnumerateBoundSourcesForAction(context.session, &enumerateInfo,
                                              static_cast<uint32_t>(sources.size()), &sourceCount,
                                              sources.data()));
    CHECK(sources[0] == selectClickPath);

    char localizedName[XR_MAX_PATH_LENGTH] = {};
    uint32_t localizedNameCount = 0;
    XrInputSourceLocalizedNameGetInfo localizedNameInfo = {
        XR_TYPE_INPUT_SOURCE_LOCALIZED_NAME_GET_INFO};
    localizedNameInfo.sourcePath = selectClickPath;
    localizedNameInfo.whichComponents =
        XR_INPUT_SOURCE_LOCALIZED_NAME_USER_PATH_BIT | XR_INPUT_SOURCE_LOCALIZED_NAME_COMPONENT_BIT;
    XR_CHECK(xrGetInputSourceLocalizedName(context.session, &localizedNameInfo,
                                           sizeof(localizedName), &localizedNameCount, localizedName));
    CHECK(std::string(localizedName).find("Left Hand") != std::string::npos);
    CHECK(std::string(localizedName).find("Select") != std::string::npos);

    XR_CHECK(xrDestroyAction(selectAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Action state queries validate attachment subaction paths and action types", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath selectClickPath = context.Path("/user/hand/left/input/select/click");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "validate", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Validate", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction booleanAction = XR_NULL_HANDLE;
    XrActionCreateInfo booleanCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    booleanCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
    booleanCreateInfo.countSubactionPaths = 1;
    booleanCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(booleanCreateInfo.actionName, "boolean_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(booleanCreateInfo.localizedActionName, "Boolean Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &booleanCreateInfo, &booleanAction));

    XrAction hapticAction = XR_NULL_HANDLE;
    XrActionCreateInfo hapticCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    hapticCreateInfo.actionType = XR_ACTION_TYPE_VIBRATION_OUTPUT;
    hapticCreateInfo.countSubactionPaths = 1;
    hapticCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(hapticCreateInfo.actionName, "haptic_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(hapticCreateInfo.localizedActionName, "Haptic Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &hapticCreateInfo, &hapticAction));

    XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = booleanAction;
    getInfo.subactionPath = leftHandPath;

    XrActionStateBoolean booleanState = {XR_TYPE_ACTION_STATE_BOOLEAN};
    CHECK(xrGetActionStateBoolean(context.session, &getInfo, &booleanState) ==
          XR_ERROR_ACTIONSET_NOT_ATTACHED);

    XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
    CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath, &interactionProfileState) ==
          XR_ERROR_ACTIONSET_NOT_ATTACHED);

    uint32_t sourceCount = 0;
    XrBoundSourcesForActionEnumerateInfo enumerateInfo = {
        XR_TYPE_BOUND_SOURCES_FOR_ACTION_ENUMERATE_INFO};
    enumerateInfo.action = booleanAction;
    CHECK(xrEnumerateBoundSourcesForAction(context.session, &enumerateInfo, 0, &sourceCount, nullptr) ==
          XR_ERROR_ACTIONSET_NOT_ATTACHED);

    XrHapticActionInfo hapticActionInfo = {XR_TYPE_HAPTIC_ACTION_INFO};
    hapticActionInfo.action = hapticAction;
    hapticActionInfo.subactionPath = leftHandPath;
    XrHapticVibration vibration = {XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = 1.0f;
    vibration.frequency = XR_FREQUENCY_UNSPECIFIED;
    vibration.duration = XR_MIN_HAPTIC_DURATION;
    CHECK(xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                reinterpret_cast<XrHapticBaseHeader*>(&vibration)) ==
          XR_ERROR_ACTIONSET_NOT_ATTACHED);
    CHECK(xrStopHapticFeedback(context.session, &hapticActionInfo) ==
          XR_ERROR_ACTIONSET_NOT_ATTACHED);

    XrSessionActionSetsAttachInfo invalidAttachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    invalidAttachInfo.countActionSets = 0;
    CHECK(xrAttachSessionActionSets(context.session, &invalidAttachInfo) ==
          XR_ERROR_VALIDATION_FAILURE);

    XrActionSuggestedBinding binding = {booleanAction, selectClickPath};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/khr/simple_controller");
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XrAction lateAction = XR_NULL_HANDLE;
    CHECK(xrCreateAction(actionSet, &booleanCreateInfo, &lateAction) ==
          XR_ERROR_ACTIONSETS_ALREADY_ATTACHED);

    getInfo.subactionPath = XR_NULL_PATH;
    XR_CHECK(xrGetActionStateBoolean(context.session, &getInfo, &booleanState));

    getInfo.subactionPath = context.Path("/user/gamepad");
    CHECK(xrGetActionStateBoolean(context.session, &getInfo, &booleanState) ==
          XR_ERROR_PATH_UNSUPPORTED);

    getInfo.subactionPath = static_cast<XrPath>(0x12345678);
    CHECK(xrGetActionStateBoolean(context.session, &getInfo, &booleanState) ==
          XR_ERROR_PATH_INVALID);

    getInfo.subactionPath = leftHandPath;
    XrActionStateFloat floatState = {XR_TYPE_ACTION_STATE_FLOAT};
    XrActionStateVector2f vectorState = {XR_TYPE_ACTION_STATE_VECTOR2F};
    XrActionStatePose poseState = {XR_TYPE_ACTION_STATE_POSE};
    CHECK(xrGetActionStateFloat(context.session, &getInfo, &floatState) ==
          XR_ERROR_ACTION_TYPE_MISMATCH);
    CHECK(xrGetActionStateVector2f(context.session, &getInfo, &vectorState) ==
          XR_ERROR_ACTION_TYPE_MISMATCH);
    CHECK(xrGetActionStatePose(context.session, &getInfo, &poseState) ==
          XR_ERROR_ACTION_TYPE_MISMATCH);
    CHECK((xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                 reinterpret_cast<XrHapticBaseHeader*>(&vibration)) ==
           XR_SESSION_NOT_FOCUSED));
    CHECK(xrStopHapticFeedback(context.session, &hapticActionInfo) == XR_SESSION_NOT_FOCUSED);

    XR_CHECK(xrDestroyAction(booleanAction));
    XR_CHECK(xrDestroyAction(hapticAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Action creation validates names duplicates and subaction paths", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    }, false);

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "test_action_set", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Test Action Set",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrActionSet duplicateActionSet = XR_NULL_HANDLE;
    CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &duplicateActionSet) ==
          XR_ERROR_NAME_DUPLICATED);

    XrActionSet localizedDuplicateActionSet = XR_NULL_HANDLE;
    std::strncpy(actionSetCreateInfo.actionSetName, "test_action_set_two", XR_MAX_ACTION_SET_NAME_SIZE);
    CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &localizedDuplicateActionSet) ==
          XR_ERROR_LOCALIZED_NAME_DUPLICATED);

    std::strncpy(actionSetCreateInfo.actionSetName, "INVALID_NAME", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Invalid Name", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &duplicateActionSet) ==
          XR_ERROR_PATH_FORMAT_INVALID);

    XrAction action = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
    std::strncpy(actionCreateInfo.actionName, "test_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Test Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &action));

    XrAction duplicateAction = XR_NULL_HANDLE;
    CHECK(xrCreateAction(actionSet, &actionCreateInfo, &duplicateAction) == XR_ERROR_NAME_DUPLICATED);

    XrAction localizedDuplicateAction = XR_NULL_HANDLE;
    std::strncpy(actionCreateInfo.actionName, "test_action_two", XR_MAX_ACTION_NAME_SIZE);
    CHECK(xrCreateAction(actionSet, &actionCreateInfo, &localizedDuplicateAction) ==
          XR_ERROR_LOCALIZED_NAME_DUPLICATED);

    std::strncpy(actionCreateInfo.actionName, "invalid name", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Invalid Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    CHECK(xrCreateAction(actionSet, &actionCreateInfo, &duplicateAction) ==
          XR_ERROR_PATH_FORMAT_INVALID);

    XrPath invalidSubactionPath = context.Path("/user/head");
    actionCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    std::strncpy(actionCreateInfo.actionName, "float_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Float Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    actionCreateInfo.countSubactionPaths = 1;
    actionCreateInfo.subactionPaths = &invalidSubactionPath;
    CHECK(xrCreateAction(actionSet, &actionCreateInfo, &duplicateAction) == XR_ERROR_PATH_UNSUPPORTED);

    XrPath duplicateSubactionPaths[2] = {context.Path("/user/hand/left"), context.Path("/user/hand/left")};
    actionCreateInfo.countSubactionPaths = 2;
    actionCreateInfo.subactionPaths = duplicateSubactionPaths;
    CHECK(xrCreateAction(actionSet, &actionCreateInfo, &duplicateAction) == XR_ERROR_PATH_UNSUPPORTED);

    XR_CHECK(xrDestroyAction(action));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Suggest interaction profile bindings validates known profiles and paths", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    });

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "bindings", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Bindings", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction action = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
    std::strncpy(actionCreateInfo.actionName, "select", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Select", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &action));

    XrActionSuggestedBinding binding = {action, context.Path("/user/hand/left/input/select/click")};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;

    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/khr/simple_controller");
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    suggestedBindings.countSuggestedBindings = 0;
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_VALIDATION_FAILURE);

    suggestedBindings.countSuggestedBindings = 1;
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/khr/another_controller");
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_PATH_UNSUPPORTED);

    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/khr/simple_controller");
    binding.binding = context.Path("/user/hand/right");
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_PATH_UNSUPPORTED);

    binding.binding = context.Path("/user/hand/left/input/select/click");
    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_ACTIONSETS_ALREADY_ATTACHED);

    XR_CHECK(xrDestroyAction(action));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Suggest interaction profile bindings rejects unavailable extension-gated components",
          "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
    });

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "gated_bindings", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Gated Bindings",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction poseAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_POSE_INPUT;
    std::strncpy(actionCreateInfo.actionName, "pose_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Pose Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &poseAction));

    XrActionSuggestedBinding binding = {poseAction, context.Path("/user/hand/left/input/pinch_ext/pose")};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/khr/simple_controller");
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_PATH_UNSUPPORTED);

    binding.binding = context.Path("/user/hand/left/input/trackpad/dpad_up");
    CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings) ==
          XR_ERROR_PATH_UNSUPPORTED);

    XR_CHECK(xrDestroyAction(poseAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Suggest interaction profile bindings takes the Steam Frame profile only with its extension",
          "[runtime][actions]")
{
    auto suggestFrameBindings = [](RuntimeSessionContext& context) -> XrResult
    {

        XrActionSet actionSet = XR_NULL_HANDLE;
        XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
        std::strncpy(actionSetCreateInfo.actionSetName, "frame", XR_MAX_ACTION_SET_NAME_SIZE);
        std::strncpy(actionSetCreateInfo.localizedActionSetName, "Frame", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
        XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

        XrAction buttonAction = XR_NULL_HANDLE;
        XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
        actionCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
        std::strncpy(actionCreateInfo.actionName, "button", XR_MAX_ACTION_NAME_SIZE);
        std::strncpy(actionCreateInfo.localizedActionName, "Button", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
        XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &buttonAction));

        // The Frame's d-pad is its own buttons (dpad_up/click), not a trackpad's emulated dpad_up.
        std::array<XrActionSuggestedBinding, 3> bindings = {{
            {buttonAction, context.Path("/user/hand/left/input/dpad_up/click")},
            {buttonAction, context.Path("/user/hand/right/input/x/click")},
            {buttonAction, context.Path("/user/hand/left/input/bumper/click")},
        }};
        XrInteractionProfileSuggestedBinding suggestedBindings = {
            XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggestedBindings.interactionProfile =
            context.Path("/interaction_profiles/valve/frame_controller_valve");
        suggestedBindings.suggestedBindings = bindings.data();
        suggestedBindings.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
        const XrResult result = xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings);

        XR_CHECK(xrDestroyAction(buttonAction));
        XR_CHECK(xrDestroyActionSet(actionSet));
        return result;
    };

    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CHECK(suggestFrameBindings(context) == XR_ERROR_PATH_UNSUPPORTED);
    }
    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME, "XR_VALVE_frame_controller_interaction"});
        CHECK(suggestFrameBindings(context) == XR_SUCCESS);
    }
}

TEST_CASE("Suggest interaction profile bindings accepts hand interaction components when enabled",
          "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_INTERACTION_EXTENSION_NAME,
    });

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "enabled_ext_bindings", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Enabled Ext Bindings",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction poseAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_POSE_INPUT;
    std::strncpy(actionCreateInfo.actionName, "ext_pose_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Ext Pose Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &poseAction));

    XrActionSuggestedBinding binding = {poseAction, context.Path("/user/hand/right/input/pinch_ext/pose")};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    binding.binding = context.Path("/user/hand/right/input/poke_ext/pose");
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XR_CHECK(xrDestroyAction(poseAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Suggest interaction profile bindings enforces availability-gated component paths",
          "[runtime][actions]")
{
    RuntimeSessionContext handContext({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_INTERACTION_EXTENSION_NAME,
    },
                                      false);

    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "availability_set", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Availability Set",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);

    XrActionSet actionSet = XR_NULL_HANDLE;
    XR_CHECK(xrCreateActionSet(handContext.instance, &actionSetCreateInfo, &actionSet));

    XrActionCreateInfo booleanActionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    booleanActionCreateInfo.actionType = XR_ACTION_TYPE_BOOLEAN_INPUT;
    std::strncpy(booleanActionCreateInfo.actionName, "availability_bool", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(booleanActionCreateInfo.localizedActionName, "Availability Bool",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);

    XrAction booleanAction = XR_NULL_HANDLE;
    XR_CHECK(xrCreateAction(actionSet, &booleanActionCreateInfo, &booleanAction));

    XrActionCreateInfo floatActionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    floatActionCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    std::strncpy(floatActionCreateInfo.actionName, "availability_float", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(floatActionCreateInfo.localizedActionName, "Availability Float",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);

    XrAction floatAction = XR_NULL_HANDLE;
    XR_CHECK(xrCreateAction(actionSet, &floatActionCreateInfo, &floatAction));

    XrActionSuggestedBinding unsupportedBinding[] = {
        {booleanAction, handContext.Path("/user/hand/right/input/trigger/proximity_fb")},
    };
    XrInteractionProfileSuggestedBinding unsupportedSuggestInfo = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    unsupportedSuggestInfo.interactionProfile =
        handContext.Path("/interaction_profiles/oculus/touch_controller");
    unsupportedSuggestInfo.suggestedBindings = unsupportedBinding;
    unsupportedSuggestInfo.countSuggestedBindings = 1;
    REQUIRE(xrSuggestInteractionProfileBindings(handContext.instance, &unsupportedSuggestInfo) ==
            XR_ERROR_PATH_UNSUPPORTED);

    XrActionSuggestedBinding readyBindings[] = {
        {booleanAction, handContext.Path("/user/hand/left/input/pinch_ext/ready_ext")},
        {booleanAction, handContext.Path("/user/hand/left/input/grasp_ext/ready_ext")},
        {booleanAction, handContext.Path("/user/hand/left/input/aim_activate_ext/ready_ext")},
        {booleanAction, handContext.Path("/user/hand/right/input/pinch_ext/ready_ext")},
        {booleanAction, handContext.Path("/user/hand/right/input/grasp_ext/ready_ext")},
        {booleanAction, handContext.Path("/user/hand/right/input/aim_activate_ext/ready_ext")},
        {floatAction, handContext.Path("/user/hand/left/input/aim_activate_ext/value")},
        {floatAction, handContext.Path("/user/hand/right/input/aim_activate_ext/value")},
    };
    XrInteractionProfileSuggestedBinding readySuggestInfo = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    readySuggestInfo.interactionProfile =
        handContext.Path("/interaction_profiles/ext/hand_interaction_ext");
    readySuggestInfo.suggestedBindings = readyBindings;
    readySuggestInfo.countSuggestedBindings = std::size(readyBindings);
    XR_CHECK(xrSuggestInteractionProfileBindings(handContext.instance, &readySuggestInfo));

    XR_CHECK(xrDestroyAction(booleanAction));
    XR_CHECK(xrDestroyAction(floatAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Suggest interaction profile bindings accepts grip surface for hand interaction in 1.1",
          "[runtime][actions]")
{

    XrInstanceCreateInfo createInfo11 = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo11.applicationInfo.applicationName, "runtime_tests_hand_11",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo11.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 1, 0);
    const char* extensions11[] = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_INTERACTION_EXTENSION_NAME,
    };
    createInfo11.enabledExtensionCount = std::size(extensions11);
    createInfo11.enabledExtensionNames = extensions11;

    XrInstance instance11 = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo11, &instance11));

    XrActionSetCreateInfo actionSetCreateInfo11 = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo11.actionSetName, "availability11_set",
                 XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo11.localizedActionSetName, "Availability 11 Set",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);

    XrActionSet actionSet11 = XR_NULL_HANDLE;
    XR_CHECK(xrCreateActionSet(instance11, &actionSetCreateInfo11, &actionSet11));

    XrActionCreateInfo poseActionCreateInfo11 = {XR_TYPE_ACTION_CREATE_INFO};
    poseActionCreateInfo11.actionType = XR_ACTION_TYPE_POSE_INPUT;
    std::strncpy(poseActionCreateInfo11.actionName, "availability11_pose", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(poseActionCreateInfo11.localizedActionName, "Availability 11 Pose",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);

    XrAction poseAction11 = XR_NULL_HANDLE;
    XR_CHECK(xrCreateAction(actionSet11, &poseActionCreateInfo11, &poseAction11));

    XrPath leftGripSurface11 = XR_NULL_PATH;
    XrPath rightGripSurface11 = XR_NULL_PATH;
    XrPath handProfile11 = XR_NULL_PATH;
    XR_CHECK(xrStringToPath(instance11, "/user/hand/left/input/grip_surface/pose", &leftGripSurface11));
    XR_CHECK(xrStringToPath(instance11, "/user/hand/right/input/grip_surface/pose", &rightGripSurface11));
    XR_CHECK(xrStringToPath(instance11, "/interaction_profiles/ext/hand_interaction_ext", &handProfile11));

    XrActionSuggestedBinding gripSurfaceBindings[] = {
        {poseAction11, leftGripSurface11},
        {poseAction11, rightGripSurface11},
    };
    XrInteractionProfileSuggestedBinding gripSurfaceSuggestInfo = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    gripSurfaceSuggestInfo.interactionProfile = handProfile11;
    gripSurfaceSuggestInfo.suggestedBindings = gripSurfaceBindings;
    gripSurfaceSuggestInfo.countSuggestedBindings = std::size(gripSurfaceBindings);
    XR_CHECK(xrSuggestInteractionProfileBindings(instance11, &gripSurfaceSuggestInfo));

    XR_CHECK(xrDestroyAction(poseAction11));
    XR_CHECK(xrDestroyActionSet(actionSet11));
    XR_CHECK(xrDestroyInstance(instance11));
}

TEST_CASE("Quest Touch profile reports float and vector inputs", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath touchControllerPath = context.Path("/interaction_profiles/oculus/touch_controller");
    XrPath triggerValuePath = context.Path("/user/hand/left/input/trigger/value");
    XrPath thumbstickPath = context.Path("/user/hand/left/input/thumbstick");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "touch", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Touch", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction triggerAction = XR_NULL_HANDLE;
    XrActionCreateInfo triggerCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    triggerCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    triggerCreateInfo.countSubactionPaths = 1;
    triggerCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(triggerCreateInfo.actionName, "trigger", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(triggerCreateInfo.localizedActionName, "Trigger", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &triggerCreateInfo, &triggerAction));

    XrAction thumbstickAction = XR_NULL_HANDLE;
    XrActionCreateInfo thumbstickCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    thumbstickCreateInfo.actionType = XR_ACTION_TYPE_VECTOR2F_INPUT;
    thumbstickCreateInfo.countSubactionPaths = 1;
    thumbstickCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(thumbstickCreateInfo.actionName, "thumbstick", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(thumbstickCreateInfo.localizedActionName, "Thumbstick", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &thumbstickCreateInfo, &thumbstickAction));

    std::array<XrActionSuggestedBinding, 2> bindings = {{
        {triggerAction, triggerValuePath},
        {thumbstickAction, thumbstickPath},
    }};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = touchControllerPath;
    suggestedBindings.suggestedBindings = bindings.data();
    suggestedBindings.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, touchControllerPath, leftHandPath, XR_TRUE));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/trigger/value"), 0.7f));
    XR_CHECK(context.setInputDeviceStateVector2fEXT(context.session, leftHandPath,
                                                    context.Path("/input/thumbstick"), {0.25f, -0.5f}));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
    XR_CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath, &interactionProfileState));
    CHECK(interactionProfileState.interactionProfile == touchControllerPath);

    XrActionStateGetInfo triggerGetInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    triggerGetInfo.action = triggerAction;
    triggerGetInfo.subactionPath = leftHandPath;
    XrActionStateFloat floatState = {XR_TYPE_ACTION_STATE_FLOAT};
    XR_CHECK(xrGetActionStateFloat(context.session, &triggerGetInfo, &floatState));
    CHECK(floatState.isActive == XR_TRUE);
    CHECK_THAT(floatState.currentState, WithinAbs(0.7f, 0.001f));

    XrActionStateGetInfo thumbstickGetInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    thumbstickGetInfo.action = thumbstickAction;
    thumbstickGetInfo.subactionPath = leftHandPath;
    XrActionStateVector2f vectorState = {XR_TYPE_ACTION_STATE_VECTOR2F};
    XR_CHECK(xrGetActionStateVector2f(context.session, &thumbstickGetInfo, &vectorState));
    CHECK(vectorState.isActive == XR_TRUE);
    CHECK_THAT(vectorState.currentState.x, WithinAbs(0.25f, 0.001f));
    CHECK_THAT(vectorState.currentState.y, WithinAbs(-0.5f, 0.001f));

    XR_CHECK(xrDestroyAction(triggerAction));
    XR_CHECK(xrDestroyAction(thumbstickAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Quest Touch profile binds bare trigger and squeeze paths to their values", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath touchControllerPath = context.Path("/interaction_profiles/oculus/touch_controller");
    XrPath bareTriggerPath = context.Path("/user/hand/left/input/trigger");
    XrPath bareSqueezePath = context.Path("/user/hand/left/input/squeeze");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "bare", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Bare", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    auto createAction = [&](XrActionType type, const char* name) {
        XrAction action = XR_NULL_HANDLE;
        XrActionCreateInfo createInfo = {XR_TYPE_ACTION_CREATE_INFO};
        createInfo.actionType = type;
        createInfo.countSubactionPaths = 1;
        createInfo.subactionPaths = &leftHandPath;
        std::strncpy(createInfo.actionName, name, XR_MAX_ACTION_NAME_SIZE);
        std::strncpy(createInfo.localizedActionName, name, XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
        XR_CHECK(xrCreateAction(actionSet, &createInfo, &action));
        return action;
    };
    XrAction triggerAction = createAction(XR_ACTION_TYPE_FLOAT_INPUT, "trigger");
    XrAction squeezeAction = createAction(XR_ACTION_TYPE_FLOAT_INPUT, "squeeze");

    std::array<XrActionSuggestedBinding, 2> bindings = {{
        {triggerAction, bareTriggerPath},
        {squeezeAction, bareSqueezePath},
    }};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = touchControllerPath;
    suggestedBindings.suggestedBindings = bindings.data();
    suggestedBindings.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, touchControllerPath, leftHandPath, XR_TRUE));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/trigger/value"), 0.7f));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/squeeze/value"), 0.8f));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.subactionPath = leftHandPath;
    XrActionStateFloat floatState = {XR_TYPE_ACTION_STATE_FLOAT};

    getInfo.action = triggerAction;
    XR_CHECK(xrGetActionStateFloat(context.session, &getInfo, &floatState));
    CHECK(floatState.isActive == XR_TRUE);
    CHECK_THAT(floatState.currentState, WithinAbs(0.7f, 0.001f));

    getInfo.action = squeezeAction;
    XR_CHECK(xrGetActionStateFloat(context.session, &getInfo, &floatState));
    CHECK(floatState.isActive == XR_TRUE);
    CHECK_THAT(floatState.currentState, WithinAbs(0.8f, 0.001f));

    XR_CHECK(xrDestroyAction(triggerAction));
    XR_CHECK(xrDestroyAction(squeezeAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Quest Pico and simple profiles report float inputs through automation", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
#ifdef XR_META_touch_controller_plus
        XR_META_TOUCH_CONTROLLER_PLUS_EXTENSION_NAME,
#endif
    });

    XrPath leftHandPath = context.Path("/user/hand/left");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "multi_controller",
                 XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Multi Controller",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction valueAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    actionCreateInfo.countSubactionPaths = 1;
    actionCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(actionCreateInfo.actionName, "controller_value", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Controller Value",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &valueAction));

    struct ProfileCase
    {
        const char* profilePath;
        const char* bindingPath;
        const char* statePath;
        float value;
    };

    const ProfileCase profiles[] = {
        {"/interaction_profiles/oculus/touch_controller",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.20f},
        {"/interaction_profiles/meta/touch_controller_quest_2",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.35f},
        {"/interaction_profiles/meta/touch_plus_controller",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.50f},
#ifdef XR_META_touch_controller_plus
        {"/interaction_profiles/meta/touch_controller_plus",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.55f},
#endif
        {"/interaction_profiles/bytedance/pico_neo3_controller",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.65f},
        {"/interaction_profiles/bytedance/pico4_controller",
         "/user/hand/left/input/trigger/value",
         "/input/trigger/value",
         0.80f},
        {"/interaction_profiles/khr/simple_controller",
         "/user/hand/left/input/select/value",
         "/input/select/value",
         0.95f},
    };

    for (const ProfileCase& profile : profiles)
    {
        XrActionSuggestedBinding binding = {
            valueAction, context.Path(profile.bindingPath)};
        XrInteractionProfileSuggestedBinding suggestedBindings = {
            XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggestedBindings.interactionProfile = context.Path(profile.profilePath);
        suggestedBindings.suggestedBindings = &binding;
        suggestedBindings.countSuggestedBindings = 1;
        XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));
    }

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;

    for (const ProfileCase& profile : profiles)
    {
        INFO(profile.profilePath);
        XrPath interactionProfile = context.Path(profile.profilePath);
        XR_CHECK(context.setInputDeviceActiveEXT(context.session, interactionProfile,
                                                 leftHandPath, XR_TRUE));
        XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                     context.Path(profile.statePath),
                                                     profile.value));
        XR_CHECK(xrSyncActions(context.session, &syncInfo));

        XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
        XR_CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath,
                                                &interactionProfileState));
        CHECK(interactionProfileState.interactionProfile == interactionProfile);

        XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
        getInfo.action = valueAction;
        getInfo.subactionPath = leftHandPath;
        XrActionStateFloat state = {XR_TYPE_ACTION_STATE_FLOAT};
        XR_CHECK(xrGetActionStateFloat(context.session, &getInfo, &state));
        CHECK(state.isActive == XR_TRUE);
        CHECK_THAT(state.currentState, WithinAbs(profile.value, 0.001f));
    }

    XR_CHECK(xrDestroyAction(valueAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

#ifdef XR_META_touch_controller_plus
TEST_CASE("Touch Plus extension profile is selectable for OpenXR 1.0 apps",
          "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
        XR_META_TOUCH_CONTROLLER_PLUS_EXTENSION_NAME,
    },
                                  true, XR_MAKE_VERSION(1, 0, 57));

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath touchPlusPath = context.Path("/interaction_profiles/meta/touch_controller_plus");
    XrPath triggerValuePath = context.Path("/user/hand/left/input/trigger/value");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "touch_plus_ext",
                 XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Touch Plus Ext",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction triggerAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    actionCreateInfo.countSubactionPaths = 1;
    actionCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(actionCreateInfo.actionName, "touch_plus_ext_trigger",
                 XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Touch Plus Ext Trigger",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &triggerAction));

    XrActionSuggestedBinding binding = {triggerAction, triggerValuePath};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = touchPlusPath;
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, touchPlusPath,
                                             leftHandPath, XR_TRUE));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/trigger/value"), 0.66f));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
    XR_CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath,
                                            &interactionProfileState));
    CHECK(interactionProfileState.interactionProfile == touchPlusPath);

    XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = triggerAction;
    getInfo.subactionPath = leftHandPath;
    XrActionStateFloat state = {XR_TYPE_ACTION_STATE_FLOAT};
    XR_CHECK(xrGetActionStateFloat(context.session, &getInfo, &state));
    CHECK(state.isActive == XR_TRUE);
    CHECK_THAT(state.currentState, WithinAbs(0.66f, 0.001f));

    XR_CHECK(xrDestroyAction(triggerAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}
#endif

TEST_CASE("Touch Plus promoted profile is selectable for OpenXR 1.1 apps",
          "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
    },
                                  true, XR_MAKE_VERSION(1, 1, 0));

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath promotedTouchPlusPath = context.Path("/interaction_profiles/meta/touch_plus_controller");
    XrPath triggerValuePath = context.Path("/user/hand/left/input/trigger/value");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "touch_plus_11",
                 XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Touch Plus 11",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction triggerAction = XR_NULL_HANDLE;
    XrActionCreateInfo actionCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    actionCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    actionCreateInfo.countSubactionPaths = 1;
    actionCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(actionCreateInfo.actionName, "touch_plus_11_trigger",
                 XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(actionCreateInfo.localizedActionName, "Touch Plus 11 Trigger",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &actionCreateInfo, &triggerAction));

    XrActionSuggestedBinding binding = {triggerAction, triggerValuePath};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = promotedTouchPlusPath;
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, promotedTouchPlusPath,
                                             leftHandPath, XR_TRUE));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/trigger/value"), 0.58f));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrInteractionProfileState interactionProfileState = {XR_TYPE_INTERACTION_PROFILE_STATE};
    XR_CHECK(xrGetCurrentInteractionProfile(context.session, leftHandPath,
                                            &interactionProfileState));
    CHECK(interactionProfileState.interactionProfile == promotedTouchPlusPath);

    XrActionStateGetInfo getInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    getInfo.action = triggerAction;
    getInfo.subactionPath = leftHandPath;
    XrActionStateFloat state = {XR_TYPE_ACTION_STATE_FLOAT};
    XR_CHECK(xrGetActionStateFloat(context.session, &getInfo, &state));
    CHECK(state.isActive == XR_TRUE);
    CHECK_THAT(state.currentState, WithinAbs(0.58f, 0.001f));

    XR_CHECK(xrDestroyAction(triggerAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Inactive action spaces clear location flags", "[runtime][actions]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath touchControllerPath = context.Path("/interaction_profiles/oculus/touch_controller");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "inactive_pose", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Inactive Pose",
                 XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction poseAction = XR_NULL_HANDLE;
    XrActionCreateInfo poseCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    poseCreateInfo.actionType = XR_ACTION_TYPE_POSE_INPUT;
    poseCreateInfo.countSubactionPaths = 1;
    poseCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(poseCreateInfo.actionName, "inactive_grip", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(poseCreateInfo.localizedActionName, "Inactive Grip",
                 XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &poseCreateInfo, &poseAction));

    XrActionSuggestedBinding binding = {
        poseAction, context.Path("/user/hand/left/input/grip/pose")};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = touchControllerPath;
    suggestedBindings.suggestedBindings = &binding;
    suggestedBindings.countSuggestedBindings = 1;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, touchControllerPath,
                                             leftHandPath, XR_FALSE));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrActionStateGetInfo poseGetInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    poseGetInfo.action = poseAction;
    poseGetInfo.subactionPath = leftHandPath;
    XrActionStatePose poseState = {XR_TYPE_ACTION_STATE_POSE};
    XR_CHECK(xrGetActionStatePose(context.session, &poseGetInfo, &poseState));
    CHECK(poseState.isActive == XR_FALSE);

    XrSpace actionSpace = XR_NULL_HANDLE;
    XrActionSpaceCreateInfo actionSpaceCreateInfo = {XR_TYPE_ACTION_SPACE_CREATE_INFO};
    actionSpaceCreateInfo.action = poseAction;
    actionSpaceCreateInfo.subactionPath = leftHandPath;
    actionSpaceCreateInfo.poseInActionSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    XR_CHECK(xrCreateActionSpace(context.session, &actionSpaceCreateInfo, &actionSpace));

    XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
    XR_CHECK(xrLocateSpace(actionSpace, context.localSpace, 1, &location));
    CHECK(location.locationFlags == 0);

    XrViewLocateInfo locateInfo = {XR_TYPE_VIEW_LOCATE_INFO};
    locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    locateInfo.displayTime = 1;
    locateInfo.space = actionSpace;
    XrViewState viewState = {XR_TYPE_VIEW_STATE};
    uint32_t viewCount = 0;
    XR_CHECK(xrLocateViews(context.session, &locateInfo, &viewState, 0, &viewCount, nullptr));
    CHECK(viewState.viewStateFlags == 0);

    std::array<XrView, 2> views = {{{XR_TYPE_VIEW}, {XR_TYPE_VIEW}}};
    XR_CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                          static_cast<uint32_t>(views.size()), &viewCount, views.data()));
    CHECK(viewState.viewStateFlags == 0);

    XR_CHECK(xrDestroySpace(actionSpace));
    XR_CHECK(xrDestroyAction(poseAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Hand interaction pose and value inputs work through automation", "[runtime][hand]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_CONFORMANCE_AUTOMATION_EXTENSION_NAME,
        XR_EXT_HAND_INTERACTION_EXTENSION_NAME,
    });

    XrPath leftHandPath = context.Path("/user/hand/left");
    XrPath handInteractionPath = context.Path("/interaction_profiles/ext/hand_interaction_ext");
    XrPath pinchPosePath = context.Path("/user/hand/left/input/pinch_ext/pose");
    XrPath pinchValuePath = context.Path("/user/hand/left/input/pinch_ext/value");

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "hands", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Hands", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction pinchPoseAction = XR_NULL_HANDLE;
    XrActionCreateInfo poseCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    poseCreateInfo.actionType = XR_ACTION_TYPE_POSE_INPUT;
    poseCreateInfo.countSubactionPaths = 1;
    poseCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(poseCreateInfo.actionName, "pinch_pose", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(poseCreateInfo.localizedActionName, "Pinch Pose", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &poseCreateInfo, &pinchPoseAction));

    XrAction pinchValueAction = XR_NULL_HANDLE;
    XrActionCreateInfo valueCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    valueCreateInfo.actionType = XR_ACTION_TYPE_FLOAT_INPUT;
    valueCreateInfo.countSubactionPaths = 1;
    valueCreateInfo.subactionPaths = &leftHandPath;
    std::strncpy(valueCreateInfo.actionName, "pinch_value", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(valueCreateInfo.localizedActionName, "Pinch Value", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &valueCreateInfo, &pinchValueAction));

    std::array<XrActionSuggestedBinding, 2> bindings = {{
        {pinchPoseAction, pinchPosePath},
        {pinchValueAction, pinchValuePath},
    }};
    XrInteractionProfileSuggestedBinding suggestedBindings = {
        XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = handInteractionPath;
    suggestedBindings.suggestedBindings = bindings.data();
    suggestedBindings.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));

    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    XR_CHECK(context.setInputDeviceActiveEXT(context.session, handInteractionPath, leftHandPath, XR_TRUE));

    XrPosef pinchPose = {};
    pinchPose.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    pinchPose.position = {0.15f, 1.25f, -0.35f};
    XR_CHECK(context.setInputDeviceLocationEXT(context.session, leftHandPath,
                                               context.Path("/input/pinch_ext/pose"),
                                               context.localSpace, pinchPose));
    XR_CHECK(context.setInputDeviceStateFloatEXT(context.session, leftHandPath,
                                                 context.Path("/input/pinch_ext/value"), 0.8f));

    XrActiveActionSet activeActionSet = {};
    activeActionSet.actionSet = actionSet;
    XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeActionSet;
    XR_CHECK(xrSyncActions(context.session, &syncInfo));

    XrActionStateGetInfo poseGetInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    poseGetInfo.action = pinchPoseAction;
    poseGetInfo.subactionPath = leftHandPath;
    XrActionStatePose poseState = {XR_TYPE_ACTION_STATE_POSE};
    XR_CHECK(xrGetActionStatePose(context.session, &poseGetInfo, &poseState));
    CHECK(poseState.isActive == XR_TRUE);

    XrSpace pinchActionSpace = XR_NULL_HANDLE;
    XrActionSpaceCreateInfo actionSpaceCreateInfo = {XR_TYPE_ACTION_SPACE_CREATE_INFO};
    actionSpaceCreateInfo.action = pinchPoseAction;
    actionSpaceCreateInfo.subactionPath = leftHandPath;
    actionSpaceCreateInfo.poseInActionSpace.orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    XR_CHECK(xrCreateActionSpace(context.session, &actionSpaceCreateInfo, &pinchActionSpace));

    XrTime sampleTime = 1;

    XrSpaceLocation spaceLocation = {XR_TYPE_SPACE_LOCATION};
    XR_CHECK(xrLocateSpace(pinchActionSpace, context.localSpace, sampleTime, &spaceLocation));
    CHECK((spaceLocation.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0);
    CHECK_THAT(spaceLocation.pose.position.x, WithinAbs(0.15f, 0.001f));
    CHECK_THAT(spaceLocation.pose.position.y, WithinAbs(1.25f, 0.001f));
    CHECK_THAT(spaceLocation.pose.position.z, WithinAbs(-0.35f, 0.001f));

    std::array<XrSpace, 1> spaces = {pinchActionSpace};
    std::array<XrSpaceLocationData, 1> locationData = {};
    std::array<XrSpaceVelocityData, 1> velocityData = {};
    XrSpaceVelocities velocities = {XR_TYPE_SPACE_VELOCITIES};
    velocities.velocityCount = static_cast<uint32_t>(velocityData.size());
    velocities.velocities = velocityData.data();

    XrSpaceLocations spaceLocations = {XR_TYPE_SPACE_LOCATIONS};
    spaceLocations.next = &velocities;
    spaceLocations.locationCount = static_cast<uint32_t>(locationData.size());
    spaceLocations.locations = locationData.data();

    XrSpacesLocateInfo spacesLocateInfo = {XR_TYPE_SPACES_LOCATE_INFO};
    spacesLocateInfo.baseSpace = context.localSpace;
    spacesLocateInfo.time = sampleTime;
    spacesLocateInfo.spaceCount = static_cast<uint32_t>(spaces.size());
    spacesLocateInfo.spaces = spaces.data();

    XR_CHECK(xrLocateSpaces(context.session, &spacesLocateInfo, &spaceLocations));
    REQUIRE(spaceLocations.locationCount == 1);
    REQUIRE(velocities.velocityCount == 1);
    CHECK((locationData[0].locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0);
    CHECK_THAT(locationData[0].pose.position.x, WithinAbs(0.15f, 0.001f));
    CHECK_THAT(locationData[0].pose.position.y, WithinAbs(1.25f, 0.001f));
    CHECK_THAT(locationData[0].pose.position.z, WithinAbs(-0.35f, 0.001f));
    XrSpaceVelocity velocity = {XR_TYPE_SPACE_VELOCITY};
    spaceLocation.next = &velocity;
    XR_CHECK(xrLocateSpace(pinchActionSpace, context.localSpace, sampleTime, &spaceLocation));
    CHECK(velocity.velocityFlags == 0);
    CHECK(velocityData[0].velocityFlags == velocity.velocityFlags);
    CHECK_THAT(velocityData[0].linearVelocity.x, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(velocityData[0].linearVelocity.y, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(velocityData[0].linearVelocity.z, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(velocityData[0].angularVelocity.x, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(velocityData[0].angularVelocity.y, WithinAbs(0.0f, 0.001f));
    CHECK_THAT(velocityData[0].angularVelocity.z, WithinAbs(0.0f, 0.001f));

    XrActionStateGetInfo valueGetInfo = {XR_TYPE_ACTION_STATE_GET_INFO};
    valueGetInfo.action = pinchValueAction;
    valueGetInfo.subactionPath = leftHandPath;
    XrActionStateFloat valueState = {XR_TYPE_ACTION_STATE_FLOAT};
    XR_CHECK(xrGetActionStateFloat(context.session, &valueGetInfo, &valueState));
    CHECK(valueState.isActive == XR_TRUE);
    CHECK_THAT(valueState.currentState, WithinAbs(0.8f, 0.001f));

    XR_CHECK(xrDestroySpace(pinchActionSpace));
    XR_CHECK(xrDestroyAction(pinchPoseAction));
    XR_CHECK(xrDestroyAction(pinchValueAction));
    XR_CHECK(xrDestroyActionSet(actionSet));
}

TEST_CASE("Hand tracking rejects zero locate time", "[runtime][hand]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_TRACKING_EXTENSION_NAME,
    });

    auto createHandTracker = reinterpret_cast<PFN_xrCreateHandTrackerEXT>(
        GetProc(context.instance, "xrCreateHandTrackerEXT"));
    auto destroyHandTracker = reinterpret_cast<PFN_xrDestroyHandTrackerEXT>(
        GetProc(context.instance, "xrDestroyHandTrackerEXT"));
    auto locateHandJoints = reinterpret_cast<PFN_xrLocateHandJointsEXT>(
        GetProc(context.instance, "xrLocateHandJointsEXT"));

    XrHandTrackerCreateInfoEXT createInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    createInfo.hand = XR_HAND_LEFT_EXT;
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

    XrHandTrackerEXT handTracker = XR_NULL_HANDLE;
    XR_CHECK(createHandTracker(context.session, &createInfo, &handTracker));

    std::array<XrHandJointLocationEXT, XR_HAND_JOINT_COUNT_EXT> jointLocations = {};
    XrHandJointLocationsEXT locations = {XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = static_cast<uint32_t>(jointLocations.size());
    locations.jointLocations = jointLocations.data();

    XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    locateInfo.baseSpace = context.localSpace;
    locateInfo.time = 0;

    CHECK(locateHandJoints(handTracker, &locateInfo, &locations) == XR_ERROR_TIME_INVALID);

    XR_CHECK(destroyHandTracker(handTracker));
}

TEST_CASE("Hand tracking validates joint buffer sizes and clears inactive flags", "[runtime][hand]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_TRACKING_EXTENSION_NAME,
    });

    auto createHandTracker = reinterpret_cast<PFN_xrCreateHandTrackerEXT>(
        GetProc(context.instance, "xrCreateHandTrackerEXT"));
    auto destroyHandTracker = reinterpret_cast<PFN_xrDestroyHandTrackerEXT>(
        GetProc(context.instance, "xrDestroyHandTrackerEXT"));
    auto locateHandJoints = reinterpret_cast<PFN_xrLocateHandJointsEXT>(
        GetProc(context.instance, "xrLocateHandJointsEXT"));

    XrHandTrackerCreateInfoEXT createInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    createInfo.hand = XR_HAND_LEFT_EXT;
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

    XrHandTrackerEXT handTracker = XR_NULL_HANDLE;
    XR_CHECK(createHandTracker(context.session, &createInfo, &handTracker));

    std::array<XrHandJointLocationEXT, XR_HAND_JOINT_COUNT_EXT> jointLocations = {};
    for (auto& jointLocation : jointLocations)
    {
        jointLocation.locationFlags = XR_SPACE_LOCATION_POSITION_VALID_BIT;
    }

    XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    locateInfo.baseSpace = context.localSpace;
    locateInfo.time = 1;

    XrHandJointLocationsEXT locations = {XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = static_cast<uint32_t>(jointLocations.size());
    locations.jointLocations = jointLocations.data();

    XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
    CHECK(locations.isActive == XR_FALSE);
    for (const auto& jointLocation : jointLocations)
    {
        CHECK(jointLocation.locationFlags == 0);
    }

    locations.jointCount = XR_HAND_JOINT_COUNT_EXT - 1;
    CHECK(locateHandJoints(handTracker, &locateInfo, &locations) == XR_ERROR_VALIDATION_FAILURE);

    std::array<XrHandJointVelocityEXT, XR_HAND_JOINT_COUNT_EXT> jointVelocities = {};
    XrHandJointVelocitiesEXT velocities = {XR_TYPE_HAND_JOINT_VELOCITIES_EXT};
    velocities.jointCount = XR_HAND_JOINT_COUNT_EXT - 1;
    velocities.jointVelocities = jointVelocities.data();

    locations.next = &velocities;
    locations.jointCount = XR_HAND_JOINT_COUNT_EXT;
    CHECK(locateHandJoints(handTracker, &locateInfo, &locations) == XR_ERROR_VALIDATION_FAILURE);

    locations.next = nullptr;
    locateInfo.baseSpace = XR_NULL_HANDLE;
    CHECK(locateHandJoints(handTracker, &locateInfo, &locations) == XR_ERROR_HANDLE_INVALID);

    XR_CHECK(destroyHandTracker(handTracker));
}

TEST_CASE("Hand tracking transforms located joints into baseSpace", "[runtime][hand][loopback]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_TRACKING_EXTENSION_NAME,
    });

    auto createHandTracker = reinterpret_cast<PFN_xrCreateHandTrackerEXT>(
        GetProc(context.instance, "xrCreateHandTrackerEXT"));
    auto destroyHandTracker = reinterpret_cast<PFN_xrDestroyHandTrackerEXT>(
        GetProc(context.instance, "xrDestroyHandTrackerEXT"));
    auto locateHandJoints = reinterpret_cast<PFN_xrLocateHandJointsEXT>(
        GetProc(context.instance, "xrLocateHandJointsEXT"));

    XrReferenceSpaceCreateInfo spaceInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
    XrSpace stageSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &stageSpace));

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR;
    XrSpace localFloorSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &localFloorSpace));

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    XrSpace viewSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &viewSpace));

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    spaceInfo.poseInReferenceSpace.position = {0.5f, 0.0f, 0.0f};
    XrSpace offsetLocalSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &offsetLocalSpace));

    XrHandTrackerCreateInfoEXT createInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    createInfo.hand = XR_HAND_LEFT_EXT;
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
    XrHandTrackerEXT handTracker = XR_NULL_HANDLE;
    XR_CHECK(createHandTracker(context.session, &createInfo, &handTracker));

    LoopbackTrackingPeer peer(false);
    oxr::protocol::TrackingPacket packet = {};
    // Head at (1, 1.6, -2) with +90 deg yaw around +Y anchors LOCAL there.
    packet.headPosition[0] = 1.0f;
    packet.headPosition[1] = 1.6f;
    packet.headPosition[2] = -2.0f;
    packet.headOrientation[1] = 0.70710678f;
    packet.headOrientation[3] = 0.70710678f;
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_HAND_ACTIVE;
    for (uint32_t i = 0; i < oxr::protocol::HAND_JOINT_COUNT; ++i)
    {
        packet.leftHandJoints[i][0] = 1.0f;
        packet.leftHandJoints[i][1] = 1.4f;
        packet.leftHandJoints[i][2] = -2.5f;
        packet.leftHandJoints[i][3] = 0.015f;
    }
    packet.leftHandJoints[XR_HAND_JOINT_WRIST_EXT][1] = 1.35f;
    packet.leftHandJoints[XR_HAND_JOINT_WRIST_EXT][2] = -2.4f;
    packet.leftHandJoints[XR_HAND_JOINT_MIDDLE_PROXIMAL_EXT][1] = 1.45f;
    packet.leftHandJoints[XR_HAND_JOINT_MIDDLE_PROXIMAL_EXT][2] = -2.6f;
    packet.leftHandJoints[XR_HAND_JOINT_LITTLE_PROXIMAL_EXT][0] = 0.95f;
    packet.leftHandJoints[XR_HAND_JOINT_LITTLE_PROXIMAL_EXT][1] = 1.45f;
    packet.leftHandJoints[XR_HAND_JOINT_LITTLE_PROXIMAL_EXT][2] = -2.6f;

    std::array<XrHandJointLocationEXT, XR_HAND_JOINT_COUNT_EXT> joints = {};
    XrHandJointLocationsEXT locations = {XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = static_cast<uint32_t>(joints.size());
    locations.jointLocations = joints.data();

    XrTime sampleTime = 1;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    bool received = false;
    while (std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        sampleTime = PumpTrackingFrame(context.session);
        XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        locateInfo.baseSpace = stageSpace;
        locateInfo.time = sampleTime;
        XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
        if (locations.isActive == XR_TRUE)
        {
            received = true;
            break;
        }
    }
    REQUIRE(received);

    // STAGE matches raw world coordinates.
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.x, WithinAbs(1.0f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.y, WithinAbs(1.4f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.z, WithinAbs(-2.5f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].radius, WithinAbs(0.015f, 1e-5f));

    // LOCAL is anchored at head (1, 1.6, -2) with +90 deg yaw: inv(R) * (0, -0.2, -0.5) = (0.5, -0.2, 0).
    XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    locateInfo.time = sampleTime;
    locateInfo.baseSpace = context.localSpace;
    XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
    REQUIRE(locations.isActive == XR_TRUE);
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.x, WithinAbs(0.5f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.y, WithinAbs(-0.2f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.z, WithinAbs(0.0f, 1e-4f));

    // LOCAL_FLOOR shares LOCAL's x/z + yaw at floor height y=0.
    locateInfo.baseSpace = localFloorSpace;
    XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
    REQUIRE(locations.isActive == XR_TRUE);
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.x, WithinAbs(0.5f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.y, WithinAbs(1.4f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.z, WithinAbs(0.0f, 1e-4f));

    // Offset LOCAL space shifts by poseInReferenceSpace (+0.5 on LOCAL +X).
    locateInfo.baseSpace = offsetLocalSpace;
    XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
    REQUIRE(locations.isActive == XR_TRUE);
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.x, WithinAbs(0.0f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.y, WithinAbs(-0.2f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.z, WithinAbs(0.0f, 1e-4f));

    // VIEW space matches the head pose.
    locateInfo.baseSpace = viewSpace;
    XR_CHECK(locateHandJoints(handTracker, &locateInfo, &locations));
    REQUIRE(locations.isActive == XR_TRUE);
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.x, WithinAbs(0.5f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.y, WithinAbs(-0.2f, 1e-4f));
    CHECK_THAT(joints[XR_HAND_JOINT_PALM_EXT].pose.position.z, WithinAbs(0.0f, 1e-4f));

    XR_CHECK(destroyHandTracker(handTracker));
    XR_CHECK(xrDestroySpace(offsetLocalSpace));
    XR_CHECK(xrDestroySpace(viewSpace));
    XR_CHECK(xrDestroySpace(localFloorSpace));
    XR_CHECK(xrDestroySpace(stageSpace));
}

TEST_CASE("Instance creation accepts higher patch versions within supported OpenXR major.minor",
          "[runtime][loader][validation]")
{
    const auto tryVersion = [](XrVersion version) {
        XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
        std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_api_version_test",
                     XR_MAX_APPLICATION_NAME_SIZE);
        createInfo.applicationInfo.apiVersion = version;
        XrInstance instance = XR_NULL_HANDLE;
        const XrResult result = xrCreateInstance(&createInfo, &instance);
        if (result == XR_SUCCESS && instance != XR_NULL_HANDLE)
        {
            XR_CHECK(xrDestroyInstance(instance));
        }
        return result;
    };

    CHECK(tryVersion(XR_MAKE_VERSION(1, 0, 0)) == XR_SUCCESS);
    CHECK(tryVersion(XR_MAKE_VERSION(1, 0, 999)) == XR_SUCCESS);
    CHECK(tryVersion(XR_MAKE_VERSION(1, 1, 0)) == XR_SUCCESS);
    CHECK(tryVersion(XR_MAKE_VERSION(1, 1, 999)) == XR_SUCCESS);
    CHECK(tryVersion(XR_MAKE_VERSION(1, 2, 0)) == XR_ERROR_API_VERSION_UNSUPPORTED);
    CHECK(tryVersion(XR_MAKE_VERSION(2, 0, 0)) == XR_ERROR_API_VERSION_UNSUPPORTED);
    CHECK(tryVersion(0) == XR_ERROR_API_VERSION_UNSUPPORTED);
}

TEST_CASE("Capturing the initial LOCAL reference origin emits reference space change pending",
          "[runtime][spaces][loopback]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrReferenceSpaceCreateInfo viewInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    viewInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    viewInfo.poseInReferenceSpace.orientation.w = 1.0f;
    XrSpace viewSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &viewInfo, &viewSpace));

    // Drain initial session state events before tracking connects.
    XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
    {
        CHECK(event.type != XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING);
        event = {XR_TYPE_EVENT_DATA_BUFFER};
    }

    // Pump one frame before a client connects so the app observes pre-connect LOCAL pose.
    const XrTime preConnectTime = PumpTrackingFrame(context.session);
    XrSpaceLocation headLoc = {XR_TYPE_SPACE_LOCATION};
    XR_CHECK(xrLocateSpace(viewSpace, context.localSpace, preConnectTime, &headLoc));
    CHECK_THAT(headLoc.pose.position.y, WithinAbs(1.6f, 1e-3f));

    LoopbackTrackingPeer peer(false);
    oxr::protocol::TrackingPacket packet = {};
    packet.headPosition[0] = 0.25f;
    packet.headPosition[1] = 1.20f;
    packet.headPosition[2] = -0.50f;
    packet.headOrientation[3] = 1.0f;

    bool sawLocalChange = false;
    bool sawLocalFloorChange = false;
    XrTime localChangeTime = 0;
    XrTime sampleTime = preConnectTime;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline && !sawLocalChange)
    {
        peer.SendTracking(packet, sizeof(packet));
        sampleTime = PumpTrackingFrame(context.session);
        event = {XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
        {
            if (event.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING)
            {
                const auto* change =
                    reinterpret_cast<const XrEventDataReferenceSpaceChangePending*>(&event);
                CHECK(change->session == context.session);
                CHECK(change->changeTime > 0);
                CHECK(change->poseValid == XR_FALSE);
                CHECK_THAT(change->poseInPreviousSpace.orientation.w, WithinAbs(1.0f, 1e-5f));
                if (change->referenceSpaceType == XR_REFERENCE_SPACE_TYPE_LOCAL)
                {
                    sawLocalChange = true;
                    localChangeTime = change->changeTime;
                }
                else if (change->referenceSpaceType == XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR)
                {
                    sawLocalFloorChange = true;
                }
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
    }

    REQUIRE(sawLocalChange);
    CHECK(sawLocalFloorChange);
    CHECK(localChangeTime <= sampleTime);

    // After LOCAL capture, the head is anchored at the LOCAL origin (0, 0, 0).
    XR_CHECK(xrLocateSpace(viewSpace, context.localSpace, sampleTime, &headLoc));
    CHECK_THAT(headLoc.pose.position.x, WithinAbs(0.0f, 1e-3f));
    CHECK_THAT(headLoc.pose.position.y, WithinAbs(0.0f, 1e-3f));
    CHECK_THAT(headLoc.pose.position.z, WithinAbs(0.0f, 1e-3f));

    XR_CHECK(xrDestroySpace(viewSpace));
}

TEST_CASE("Frame API supports pipelined waits and discarded begin semantics", "[runtime][frame]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrFrameState firstFrameState = {XR_TYPE_FRAME_STATE};
    XrFrameState secondFrameState = {XR_TYPE_FRAME_STATE};
    XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
    frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;

    XR_CHECK(xrWaitFrame(context.session, nullptr, &firstFrameState));
    CHECK(xrBeginFrame(context.session, nullptr) == XR_SUCCESS);

    XR_CHECK(xrWaitFrame(context.session, nullptr, &secondFrameState));
    CHECK(xrBeginFrame(context.session, nullptr) == XR_FRAME_DISCARDED);

    frameEndInfo.displayTime = secondFrameState.predictedDisplayTime;
    CHECK(xrEndFrame(context.session, &frameEndInfo) == XR_SUCCESS);
    CHECK(xrBeginFrame(context.session, nullptr) == XR_ERROR_CALL_ORDER_INVALID);

    XrFrameState invalidTimeFrameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &invalidTimeFrameState));
    CHECK(xrBeginFrame(context.session, nullptr) == XR_SUCCESS);

    XrFrameEndInfo invalidTimeEndInfo = frameEndInfo;
    invalidTimeEndInfo.displayTime = 0;
    CHECK(xrEndFrame(context.session, &invalidTimeEndInfo) == XR_ERROR_TIME_INVALID);

    XrFrameState recoveredFrameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &recoveredFrameState));
    CHECK(xrBeginFrame(context.session, nullptr) == XR_FRAME_DISCARDED);

    frameEndInfo.displayTime = recoveredFrameState.predictedDisplayTime;
    CHECK(xrEndFrame(context.session, &frameEndInfo) == XR_SUCCESS);
}

// Reads whether a live thread has a Mach time-constraint policy. Returns false if the query failed.
static bool QueryTimeConstraintPolicy(std::thread& thread, bool& timeConstraint)
{
    thread_time_constraint_policy_data_t policy{};
    mach_msg_type_number_t count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
    boolean_t isDefault = FALSE;
    const kern_return_t result =
        thread_policy_get(pthread_mach_thread_np(thread.native_handle()), THREAD_TIME_CONSTRAINT_POLICY,
                          reinterpret_cast<thread_policy_t>(&policy), &count, &isDefault);
    timeConstraint = !isDefault;
    return result == KERN_SUCCESS;
}

TEST_CASE("pacing_thread realtime is given back when the session is destroyed", "[runtime][frame][pacing]")
{
    RuntimeConfigRestore restoreConfig;
    {
        const std::filesystem::path path = RuntimeConfigPath();
        std::filesystem::create_directories(path.parent_path());
        std::ofstream file(path);
        REQUIRE(file.is_open());
        file << "[streaming]\n"
             << "pacing_thread = \"realtime\"\n"
             << "[logging]\n"
             << "file_logging = false\n";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    // The app's render thread waits one frame, then stays alive past the session so its policy can
    // be read afterwards. Catch2 assertions stay on the test thread.
    std::promise<XrResult> waited;
    std::promise<void> release;
    std::thread renderThread([&] {
        XrFrameState frameState = {XR_TYPE_FRAME_STATE};
        waited.set_value(xrWaitFrame(context.session, nullptr, &frameState));
        release.get_future().wait();
    });
    const XrResult waitResult = waited.get_future().get();

    bool realtimeWhileRunning = false;
    const bool queriedWhileRunning = QueryTimeConstraintPolicy(renderThread, realtimeWhileRunning);

    xrDestroySpace(context.localSpace);
    context.localSpace = XR_NULL_HANDLE;
    const XrResult destroyResult = xrDestroySession(context.session);
    context.session = XR_NULL_HANDLE;

    bool realtimeAfterSession = true;
    const bool queriedAfterSession = QueryTimeConstraintPolicy(renderThread, realtimeAfterSession);

    release.set_value();
    renderThread.join();

    CHECK(waitResult == XR_SUCCESS);
    REQUIRE(queriedWhileRunning);
    CHECK(realtimeWhileRunning);
    CHECK(destroyResult == XR_SUCCESS);
    REQUIRE(queriedAfterSession);
    CHECK_FALSE(realtimeAfterSession);
}

TEST_CASE("EndFrame rejects invalid projection and quad layers", "[runtime][frame][layers]")
{
    auto runProjectionCase =
        [](auto configureProjection, XrResult expectedResult)
        {
            RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
            XrFrameState frameState = {XR_TYPE_FRAME_STATE};
            XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
            XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));

            const int64_t format = SelectColorSwapchainFormat(context.session);
            XrSwapchain swapchain = CreateColorSwapchain(context.session, format);

            XrCompositionLayerProjectionView projectionViews[2] = {};
            for (auto& view : projectionViews)
            {
                view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
                view.pose.orientation.w = 1.0f;
                view.fov.angleLeft = -0.5f;
                view.fov.angleRight = 0.5f;
                view.fov.angleUp = 0.5f;
                view.fov.angleDown = -0.5f;
                view.subImage.swapchain = swapchain;
                view.subImage.imageRect.extent = {16, 16};
            }

            configureProjection(context, swapchain, projectionViews);

            XrCompositionLayerProjection projectionLayer = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
            projectionLayer.space = context.localSpace;
            projectionLayer.viewCount = 2;
            projectionLayer.views = projectionViews;

            const XrCompositionLayerBaseHeader* layers[] = {
                reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projectionLayer),
            };

            XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
            frameEndInfo.displayTime = frameState.predictedDisplayTime;
            frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
            frameEndInfo.layerCount = 1;
            frameEndInfo.layers = layers;

            CHECK(xrEndFrame(context.session, &frameEndInfo) == expectedResult);
            XR_CHECK(xrDestroySwapchain(swapchain));
        };

    auto runQuadCase =
        [](auto configureQuad, XrResult expectedResult)
        {
            RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
            XrFrameState frameState = {XR_TYPE_FRAME_STATE};
            XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
            XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));

            const int64_t format = SelectColorSwapchainFormat(context.session);
            XrSwapchain swapchain = CreateColorSwapchain(context.session, format);

            uint32_t imageIndex = 0;
            XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
            XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
            waitInfo.timeout = 0;
            XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
            XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

            XrCompositionLayerQuad quadLayer = {XR_TYPE_COMPOSITION_LAYER_QUAD};
            quadLayer.space = context.localSpace;
            quadLayer.pose.orientation.w = 1.0f;
            quadLayer.size = {1.0f, 1.0f};
            quadLayer.subImage.swapchain = swapchain;
            quadLayer.subImage.imageRect.extent = {16, 16};

            configureQuad(context, swapchain, quadLayer);

            const XrCompositionLayerBaseHeader* layers[] = {
                reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quadLayer),
            };

            XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
            frameEndInfo.displayTime = frameState.predictedDisplayTime;
            frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
            frameEndInfo.layerCount = 1;
            frameEndInfo.layers = layers;

            CHECK(xrEndFrame(context.session, &frameEndInfo) == expectedResult);
            XR_CHECK(xrDestroySwapchain(swapchain));
        };

    runProjectionCase(
        [](const RuntimeSessionContext&, XrSwapchain, XrCompositionLayerProjectionView (&)[2]) {},
        XR_ERROR_LAYER_INVALID);

    runProjectionCase(
        [](const RuntimeSessionContext&, XrSwapchain swapchain, XrCompositionLayerProjectionView (&views)[2])
        {
            uint32_t imageIndex = 0;
            XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
            XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
            waitInfo.timeout = 0;
            XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
            XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));
            views[0].subImage.imageRect.offset.x = -1;
        },
        XR_ERROR_SWAPCHAIN_RECT_INVALID);

    runProjectionCase(
        [](const RuntimeSessionContext&, XrSwapchain swapchain, XrCompositionLayerProjectionView (&views)[2])
        {
            uint32_t imageIndex = 0;
            XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
            XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
            waitInfo.timeout = 0;
            XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
            XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));
            views[0].pose.orientation.w = 0.0f;
        },
        XR_ERROR_POSE_INVALID);

    runQuadCase(
        [](const RuntimeSessionContext&, XrSwapchain, XrCompositionLayerQuad& quad)
        {
            quad.subImage.imageArrayIndex = 1;
        },
        XR_ERROR_VALIDATION_FAILURE);
}

TEST_CASE("EndFrame accepts valid frames it streams only in part", "[runtime][frame][layers]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrSwapchain swapchain = CreateColorSwapchain(context.session, SelectColorSwapchainFormat(context.session));
    uint32_t imageIndex = 0;
    XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = 0;
    XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

    XrCompositionLayerProjectionView projectionViews[2] = {};
    for (auto& view : projectionViews)
    {
        view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
        view.pose.orientation.w = 1.0f;
        view.fov = {-0.5f, 0.5f, 0.5f, -0.5f};
        view.subImage.swapchain = swapchain;
        view.subImage.imageRect.extent = {16, 16};
    }
    XrCompositionLayerProjection projectionLayer = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    projectionLayer.space = context.localSpace;
    projectionLayer.viewCount = 2;
    projectionLayer.views = projectionViews;

    XrCompositionLayerProjectionView invalidViews[2] = {projectionViews[0], projectionViews[1]};
    invalidViews[0].pose.orientation.w = 0.0f;
    XrCompositionLayerProjection invalidProjectionLayer = projectionLayer;
    invalidProjectionLayer.views = invalidViews;

    XrCompositionLayerQuad quadLayer = {XR_TYPE_COMPOSITION_LAYER_QUAD};
    quadLayer.space = context.localSpace;
    quadLayer.pose.orientation.w = 1.0f;
    quadLayer.size = {1.0f, 1.0f};
    quadLayer.subImage.swapchain = swapchain;
    quadLayer.subImage.imageRect.extent = {16, 16};

    const auto* projection = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projectionLayer);
    const auto* quad = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quadLayer);
    std::vector<const XrCompositionLayerBaseHeader*> layers = {projection, projection};
    XrResult expectedResult = XR_SUCCESS;
    SECTION("Quad only")
    {
        layers = {quad};
    }
    SECTION("Two projection layers")
    {
        projectionLayer.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
    }
    SECTION("XR_MIN_COMPOSITION_LAYERS_SUPPORTED projection layers")
    {
        layers.assign(XR_MIN_COMPOSITION_LAYERS_SUPPORTED, projection);
    }
    SECTION("XR_MIN_COMPOSITION_LAYERS_SUPPORTED quad layers")
    {
        layers.assign(XR_MIN_COMPOSITION_LAYERS_SUPPORTED, quad);
    }
    SECTION("More layers than supported")
    {
        layers.assign(XR_MIN_COMPOSITION_LAYERS_SUPPORTED + 1, quad);
        expectedResult = XR_ERROR_LAYER_LIMIT_EXCEEDED;
    }
    SECTION("A projection layer after the streamed one is still validated")
    {
        layers[1] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&invalidProjectionLayer);
        expectedResult = XR_ERROR_POSE_INVALID;
    }

    auto drainStates = [&]() {
        std::vector<XrSessionState> states;
        XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
        {
            if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
            {
                states.push_back(reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state);
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
        return states;
    };
    drainStates();

    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));
    XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
    frameEndInfo.displayTime = frameState.predictedDisplayTime;
    frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    frameEndInfo.layerCount = static_cast<uint32_t>(layers.size());
    frameEndInfo.layers = layers.data();
    CHECK(xrEndFrame(context.session, &frameEndInfo) == expectedResult);
    if (expectedResult == XR_SUCCESS)
    {
        // An accepted frame advances the session like any other, so an application that waits
        // for VISIBLE behind a quad-only loading screen gets there.
        const std::vector<XrSessionState> states = drainStates();
        REQUIRE_FALSE(states.empty());
        CHECK(states.back() == XR_SESSION_STATE_SYNCHRONIZED);
    }

    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));
    layers = {projection};
    frameEndInfo.displayTime = frameState.predictedDisplayTime;
    frameEndInfo.layerCount = 1;
    frameEndInfo.layers = layers.data();
    XR_CHECK(xrEndFrame(context.session, &frameEndInfo));
    XR_CHECK(xrDestroySwapchain(swapchain));
}

TEST_CASE("EndFrame composites a quad over the single projection layer it streams", "[runtime][frame][layers]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrSwapchain swapchain = CreateColorSwapchain(context.session, SelectColorSwapchainFormat(context.session));
    uint32_t imageIndex = 0;
    XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = 0;
    XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

    XrCompositionLayerProjectionView firstViews[2] = {};
    for (auto& view : firstViews)
    {
        view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
        view.pose.orientation.w = 1.0f;
        view.fov = {-0.5f, 0.5f, 0.5f, -0.5f};
        view.subImage.swapchain = swapchain;
        view.subImage.imageRect.extent = {16, 16};
    }
    XrCompositionLayerProjectionView secondViews[2] = {firstViews[0], firstViews[1]};
    secondViews[0].pose.position.x = 1.0f;
    secondViews[1].pose.position.x = 1.0f;
    XrCompositionLayerProjection firstProjection = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    firstProjection.space = context.localSpace;
    firstProjection.viewCount = 2;
    firstProjection.views = firstViews;
    XrCompositionLayerProjection secondProjection = firstProjection;
    secondProjection.views = secondViews;

    XrCompositionLayerQuad quadLayer = {XR_TYPE_COMPOSITION_LAYER_QUAD};
    quadLayer.space = context.localSpace;
    quadLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
    quadLayer.pose.orientation.w = 1.0f;
    quadLayer.pose.position.z = -1.0f;
    quadLayer.size = {1.0f, 1.0f};
    quadLayer.subImage.swapchain = swapchain;
    quadLayer.subImage.imageRect.extent = {16, 16};

    // Only the first projection layer is streamed, and an overlay is placed with its poses,
    // so a frame never mixes one projection layer's poses with another's images.
    const XrCompositionLayerBaseHeader* layers[] = {
        reinterpret_cast<const XrCompositionLayerBaseHeader*>(&firstProjection),
        reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quadLayer),
        reinterpret_cast<const XrCompositionLayerBaseHeader*>(&secondProjection),
    };
    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));
    XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
    frameEndInfo.displayTime = frameState.predictedDisplayTime;
    frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    frameEndInfo.layerCount = 3;
    frameEndInfo.layers = layers;
    CHECK(xrEndFrame(context.session, &frameEndInfo) == XR_SUCCESS);

    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));
    frameEndInfo.displayTime = frameState.predictedDisplayTime;
    frameEndInfo.layerCount = 2;
    CHECK(xrEndFrame(context.session, &frameEndInfo) == XR_SUCCESS);
    XR_CHECK(xrDestroySwapchain(swapchain));
}

TEST_CASE("XR_KHR_convert_timespec_time bridges CLOCK_MONOTONIC and XrTime", "[runtime][timespec]")
{
    // Both conversion directions must be resolvable and must round-trip losslessly.
    // Exercise the no-session fallback epoch (process-global) and the
    // active-session time base.

    SECTION("No-session fallback rejects bad input and round-trips losslessly")
    {
        const char* extensions[] = {XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME};
        XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
        std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_runtime_api_tests",
                     XR_MAX_APPLICATION_NAME_SIZE);
        createInfo.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
        createInfo.enabledExtensionCount = 1;
        createInfo.enabledExtensionNames = extensions;
        XrInstance instance = XR_NULL_HANDLE;
        XR_CHECK(xrCreateInstance(&createInfo, &instance));

        auto convertTimespecToTime = reinterpret_cast<PFN_xrConvertTimespecTimeToTimeKHR>(
            GetProc(instance, "xrConvertTimespecTimeToTimeKHR"));
        auto convertTimeToTimespec = reinterpret_cast<PFN_xrConvertTimeToTimespecTimeKHR>(
            GetProc(instance, "xrConvertTimeToTimespecTimeKHR"));

        // Out-of-range tv_nsec is rejected in both parameter forms.
        struct timespec badTimespec{};
        badTimespec.tv_sec = 100;
        badTimespec.tv_nsec = 1'000'000'000L; // == 1e9 is out of [0, 1e9)
        XrTime scratch = 0;
        CHECK(convertTimespecToTime(instance, &badTimespec, &scratch) ==
              XR_ERROR_VALIDATION_FAILURE);
        badTimespec.tv_nsec = -1;
        CHECK(convertTimespecToTime(instance, &badTimespec, &scratch) ==
              XR_ERROR_VALIDATION_FAILURE);

        // A valid XrTime is strictly positive (CTS "Invalid times").
        struct timespec invalidOut{};
        CHECK(convertTimeToTimespec(instance, XrTime(0), &invalidOut) == XR_ERROR_TIME_INVALID);
        CHECK(convertTimeToTimespec(instance, XrTime(-1), &invalidOut) == XR_ERROR_TIME_INVALID);

        struct timespec now{};
        REQUIRE(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
        XrTime xrTime = 0;
        XR_CHECK(convertTimespecToTime(instance, &now, &xrTime));
        struct timespec roundTrip{};
        XR_CHECK(convertTimeToTimespec(instance, xrTime, &roundTrip));
        CHECK(roundTrip.tv_sec == now.tv_sec);
        CHECK(roundTrip.tv_nsec == now.tv_nsec);

        XR_CHECK(xrDestroyInstance(instance));
    }

    SECTION("Active session shares its time base with predicted display time")
    {
        RuntimeSessionContext context({
            XR_KHR_METAL_ENABLE_EXTENSION_NAME,
            XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME,
        });

        auto convertTimespecToTime = reinterpret_cast<PFN_xrConvertTimespecTimeToTimeKHR>(
            GetProc(context.instance, "xrConvertTimespecTimeToTimeKHR"));
        auto convertTimeToTimespec = reinterpret_cast<PFN_xrConvertTimeToTimespecTimeKHR>(
            GetProc(context.instance, "xrConvertTimeToTimespecTimeKHR"));

        // Round-trip against the session's own time base.
        struct timespec now{};
        REQUIRE(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
        XrTime xrNow = 0;
        XR_CHECK(convertTimespecToTime(context.instance, &now, &xrNow));
        struct timespec roundTrip{};
        XR_CHECK(convertTimeToTimespec(context.instance, xrNow, &roundTrip));
        CHECK(roundTrip.tv_sec == now.tv_sec);
        CHECK(roundTrip.tv_nsec == now.tv_nsec);

        // Domain sanity: the XrTime for "now" must sit in the same base as the frame
        // loop's predicted display time (within a generous few-second bound).
        XrFrameState frameState = {XR_TYPE_FRAME_STATE};
        XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
        const int64_t deltaNs =
            std::llabs(static_cast<int64_t>(frameState.predictedDisplayTime) -
                       static_cast<int64_t>(xrNow));
        CHECK(deltaNs < 5'000'000'000LL);
    }
}

TEST_CASE("EndFrame takes a cylinder layer only when its extension is enabled", "[runtime][frame][layers]")
{
    auto runCylinderCase = [](RuntimeSessionContext& context, XrResult expectedResult)
    {
        XrFrameState frameState = {XR_TYPE_FRAME_STATE};
        XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
        XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));

        const int64_t format = SelectColorSwapchainFormat(context.session);
        XrSwapchain swapchain = CreateColorSwapchain(context.session, format);
        uint32_t imageIndex = 0;
        XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
        XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
        waitInfo.timeout = 0;
        XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
        XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

        XrCompositionLayerProjectionView projectionViews[2] = {};
        for (auto& view : projectionViews)
        {
            view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
            view.pose.orientation.w = 1.0f;
            view.fov.angleLeft = -0.5f;
            view.fov.angleRight = 0.5f;
            view.fov.angleUp = 0.5f;
            view.fov.angleDown = -0.5f;
            view.subImage.swapchain = swapchain;
            view.subImage.imageRect.extent = {16, 16};
        }
        XrCompositionLayerProjection projectionLayer = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        projectionLayer.space = context.localSpace;
        projectionLayer.viewCount = 2;
        projectionLayer.views = projectionViews;

        XrCompositionLayerCylinderKHR cylinderLayer = {XR_TYPE_COMPOSITION_LAYER_CYLINDER_KHR};
        cylinderLayer.space = context.localSpace;
        cylinderLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        cylinderLayer.pose.orientation.w = 1.0f;
        cylinderLayer.pose.position.z = -1.0f;
        cylinderLayer.radius = 1.0f;
        cylinderLayer.centralAngle = 1.0f;
        cylinderLayer.aspectRatio = 2.0f;
        cylinderLayer.subImage.swapchain = swapchain;
        cylinderLayer.subImage.imageRect.extent = {16, 16};

        const XrCompositionLayerBaseHeader* layers[] = {
            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projectionLayer),
            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&cylinderLayer),
        };
        XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
        frameEndInfo.displayTime = frameState.predictedDisplayTime;
        frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        frameEndInfo.layerCount = 2;
        frameEndInfo.layers = layers;

        CHECK(xrEndFrame(context.session, &frameEndInfo) == expectedResult);
        XR_CHECK(xrDestroySwapchain(swapchain));
    };

    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME, XR_KHR_COMPOSITION_LAYER_CYLINDER_EXTENSION_NAME});
        runCylinderCase(context, XR_SUCCESS);
    }
    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        runCylinderCase(context, XR_ERROR_LAYER_INVALID);
    }
}

TEST_CASE("EndFrame accepts a released projection image while another swapchain image is acquired", "[runtime][frame][swapchain]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));

    const int64_t format = SelectColorSwapchainFormat(context.session);
    XrSwapchain swapchain = CreateColorSwapchain(context.session, format);

    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = 0;

    uint32_t releasedImageIndex = 0;
    XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &releasedImageIndex));
    XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

    uint32_t pipelinedImageIndex = 0;
    XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &pipelinedImageIndex));

    XrCompositionLayerProjectionView projectionViews[2] = {};
    for (auto& view : projectionViews)
    {
        view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
        view.pose.orientation.w = 1.0f;
        view.fov.angleLeft = -0.5f;
        view.fov.angleRight = 0.5f;
        view.fov.angleUp = 0.5f;
        view.fov.angleDown = -0.5f;
        view.subImage.swapchain = swapchain;
        view.subImage.imageRect.extent = {16, 16};
    }

    XrCompositionLayerProjection projectionLayer = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    projectionLayer.space = context.localSpace;
    projectionLayer.viewCount = 2;
    projectionLayer.views = projectionViews;

    const XrCompositionLayerBaseHeader* layers[] = {
        reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projectionLayer),
    };

    XrFrameEndInfo frameEndInfo = {XR_TYPE_FRAME_END_INFO};
    frameEndInfo.displayTime = frameState.predictedDisplayTime;
    frameEndInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    frameEndInfo.layerCount = 1;
    frameEndInfo.layers = layers;

    CHECK(xrEndFrame(context.session, &frameEndInfo) == XR_SUCCESS);

    XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));
    XR_CHECK(xrDestroySwapchain(swapchain));
}

TEST_CASE("Space and view validation matches CTS expectations", "[runtime][space]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrExtent2Df bounds = {};
    CHECK(xrGetReferenceSpaceBoundsRect(context.session, XR_REFERENCE_SPACE_TYPE_MAX_ENUM, &bounds) ==
          XR_ERROR_REFERENCE_SPACE_UNSUPPORTED);

    XrViewLocateInfo locateInfo = {XR_TYPE_VIEW_LOCATE_INFO};
    locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    locateInfo.displayTime = 0;
    locateInfo.space = context.localSpace;

    XrViewState viewState = {XR_TYPE_VIEW_STATE};
    uint32_t viewCountOutput = 0;
    std::array<XrView, 2> views = {{{XR_TYPE_VIEW}, {XR_TYPE_VIEW}}};
    CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                        static_cast<uint32_t>(views.size()), &viewCountOutput, views.data()) ==
          XR_ERROR_TIME_INVALID);

    locateInfo.displayTime = -42;
    CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                        static_cast<uint32_t>(views.size()), &viewCountOutput, views.data()) ==
          XR_ERROR_TIME_INVALID);

    locateInfo.displayTime = 1;
    locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_MONO;
    CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                        static_cast<uint32_t>(views.size()), &viewCountOutput, views.data()) ==
          XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED);

    XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
    CHECK(xrLocateSpace(context.localSpace, context.localSpace, 0, &location) ==
          XR_ERROR_TIME_INVALID);
    CHECK(xrLocateSpace(context.localSpace, context.localSpace, -42, &location) ==
          XR_ERROR_TIME_INVALID);
}

TEST_CASE("Located views honor translated and rotated reference spaces", "[runtime][spaces][views]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrViewLocateInfo locateInfo = {XR_TYPE_VIEW_LOCATE_INFO};
    locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
    locateInfo.displayTime = 1;
    locateInfo.space = context.localSpace;
    XrViewState viewState = {XR_TYPE_VIEW_STATE};
    uint32_t viewCount = 0;
    std::array<XrView, 2> localViews = {{{XR_TYPE_VIEW}, {XR_TYPE_VIEW}}};
    XR_CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                          static_cast<uint32_t>(localViews.size()), &viewCount, localViews.data()));
    REQUIRE(viewCount == 2);
    REQUIRE((viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0);

    for (XrReferenceSpaceType type : {XR_REFERENCE_SPACE_TYPE_LOCAL, XR_REFERENCE_SPACE_TYPE_VIEW})
    {
        CAPTURE(type);
        XrReferenceSpaceCreateInfo createInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        createInfo.referenceSpaceType = type;
        createInfo.poseInReferenceSpace.position = {1.0f, 2.0f, 3.0f};
        createInfo.poseInReferenceSpace.orientation = {0.0f, 0.0f, 0.70710678f, 0.70710678f};
        XrSpace space = XR_NULL_HANDLE;
        XR_CHECK(xrCreateReferenceSpace(context.session, &createInfo, &space));

        XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
        XR_CHECK(xrLocateSpace(space, context.localSpace, locateInfo.displayTime, &location));
        REQUIRE((location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0);

        locateInfo.space = space;
        std::array<XrView, 2> views = {{{XR_TYPE_VIEW}, {XR_TYPE_VIEW}}};
        XR_CHECK(xrLocateViews(context.session, &locateInfo, &viewState,
                              static_cast<uint32_t>(views.size()), &viewCount, views.data()));
        CHECK((viewState.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0);
        for (size_t i = 0; i < views.size(); ++i)
        {
            // A +90 degree Z origin rotation maps a world delta (x, y, z) to (y, -x, z).
            CHECK_THAT(views[i].pose.position.x,
                       WithinAbs(localViews[i].pose.position.y - location.pose.position.y, 0.001f));
            CHECK_THAT(views[i].pose.position.y,
                       WithinAbs(location.pose.position.x - localViews[i].pose.position.x, 0.001f));
            CHECK_THAT(views[i].pose.position.z,
                       WithinAbs(localViews[i].pose.position.z - location.pose.position.z, 0.001f));
            CHECK_THAT(views[i].pose.orientation.z, WithinAbs(-0.70710678f, 0.001f));
            CHECK_THAT(views[i].pose.orientation.w, WithinAbs(0.70710678f, 0.001f));
            CHECK(views[i].fov.angleLeft == localViews[i].fov.angleLeft);
            CHECK(views[i].fov.angleRight == localViews[i].fov.angleRight);
        }
        XR_CHECK(xrDestroySpace(space));
    }
}

TEST_CASE("Reference space bounds remain unavailable without boundary data", "[runtime][spaces]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    uint32_t spaceCount = 0;
    XR_CHECK(xrEnumerateReferenceSpaces(context.session, 0, &spaceCount, nullptr));
    std::vector<XrReferenceSpaceType> spaces(spaceCount);
    XR_CHECK(xrEnumerateReferenceSpaces(context.session, spaceCount, &spaceCount, spaces.data()));

    for (XrReferenceSpaceType space : spaces)
    {
        CAPTURE(space);
        XrExtent2Df bounds = {123.0f, 456.0f};
        CHECK(xrGetReferenceSpaceBoundsRect(context.session, space, &bounds) ==
              XR_SPACE_BOUNDS_UNAVAILABLE);
        CHECK(bounds.width == 0.0f);
        CHECK(bounds.height == 0.0f);
    }
}

TEST_CASE("Swapchain image order follows acquire wait release rules", "[runtime][swapchain]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = 0;

    int64_t format = SelectColorSwapchainFormat(context.session);
    XrSwapchain swapchain = CreateColorSwapchain(context.session, format);

    uint32_t imageCount = 0;
    XR_CHECK(xrEnumerateSwapchainImages(swapchain, 0, &imageCount, nullptr));
    REQUIRE(imageCount > 0);

    XrSwapchainImageReleaseInfo releaseInfo = {XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
    CHECK(xrWaitSwapchainImage(swapchain, &waitInfo) == XR_ERROR_CALL_ORDER_INVALID);
    CHECK(xrReleaseSwapchainImage(swapchain, &releaseInfo) == XR_ERROR_CALL_ORDER_INVALID);

    std::vector<uint32_t> acquiredIndices(imageCount, UINT32_MAX);
    for (uint32_t i = 0; i < imageCount; ++i)
    {
        XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &acquiredIndices[i]));
        CHECK(xrReleaseSwapchainImage(swapchain, &releaseInfo) == XR_ERROR_CALL_ORDER_INVALID);
    }

    uint32_t extraIndex = UINT32_MAX;
    CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &extraIndex) == XR_ERROR_CALL_ORDER_INVALID);

    for (uint32_t i = 0; i < imageCount; ++i)
    {
        XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
        CHECK(xrWaitSwapchainImage(swapchain, &waitInfo) == XR_ERROR_CALL_ORDER_INVALID);
        XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));
    }

    XR_CHECK(xrDestroySwapchain(swapchain));

    XrSwapchain staticSwapchain =
        CreateColorSwapchain(context.session, format, XR_SWAPCHAIN_CREATE_STATIC_IMAGE_BIT);
    XR_CHECK(xrAcquireSwapchainImage(staticSwapchain, nullptr, &extraIndex));
    XR_CHECK(xrWaitSwapchainImage(staticSwapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(staticSwapchain, nullptr));
    CHECK(xrAcquireSwapchainImage(staticSwapchain, nullptr, &extraIndex) == XR_ERROR_CALL_ORDER_INVALID);
    XR_CHECK(xrDestroySwapchain(staticSwapchain));
}

TEST_CASE("Swapchain creation propagates backend initialization failures", "[runtime][swapchain]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    createInfo.format = 0;
    createInfo.sampleCount = 1;
    createInfo.width = 16;
    createInfo.height = 16;
    createInfo.faceCount = 1;
    createInfo.arraySize = 1;
    createInfo.mipCount = 1;

    XrSwapchain swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_SWAPCHAIN_FORMAT_UNSUPPORTED);
    CHECK(swapchain == XR_NULL_HANDLE);
}

TEST_CASE("Swapchains accept valid mip counts and reject out-of-range mip counts",
          "[runtime][swapchain]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    createInfo.format = SelectColorSwapchainFormat(context.session);
    createInfo.sampleCount = 1;
    createInfo.width = 16;
    createInfo.height = 16;
    createInfo.faceCount = 1;
    createInfo.arraySize = 1;

    // 16x16 supports 1..5 mip levels.
    createInfo.mipCount = 5;
    XrSwapchain swapchain = XR_NULL_HANDLE;
    XR_CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain));
    REQUIRE(swapchain != XR_NULL_HANDLE);
    XR_CHECK(xrDestroySwapchain(swapchain));

    createInfo.mipCount = 0;
    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_VALIDATION_FAILURE);
    CHECK(swapchain == XR_NULL_HANDLE);

    createInfo.mipCount = 6;
    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_VALIDATION_FAILURE);
    CHECK(swapchain == XR_NULL_HANDLE);
}

TEST_CASE("Swapchain creation validates supported flags and compatible usage",
          "[runtime][swapchain][validation]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

    XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
                            XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    createInfo.format = SelectColorSwapchainFormat(context.session);
    createInfo.sampleCount = 1;
    createInfo.width = 16;
    createInfo.height = 16;
    createInfo.faceCount = 1;
    createInfo.arraySize = 1;
    createInfo.mipCount = 1;

    XrSwapchain swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.usageFlags |= XR_SWAPCHAIN_USAGE_INPUT_ATTACHMENT_BIT_KHR;
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_FEATURE_UNSUPPORTED);
    CHECK(swapchain == XR_NULL_HANDLE);

    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.format = 70; // MTLPixelFormatRGBA8Unorm, Blender's first advertised match.
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
                            XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                            XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    XR_CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain));
    REQUIRE(swapchain != XR_NULL_HANDLE);
    XR_CHECK(xrDestroySwapchain(swapchain));

    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    createInfo.createFlags = XR_SWAPCHAIN_CREATE_PROTECTED_CONTENT_BIT;
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_FEATURE_UNSUPPORTED);
    CHECK(swapchain == XR_NULL_HANDLE);

    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.createFlags = 0;
    // Godot's Metal driver renders through an sRGB/UNORM view of the swapchain texture.
    createInfo.format = 71; // MTLPixelFormatRGBA8Unorm_sRGB, Godot 4 Metal's first match.
    createInfo.arraySize = 2;
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
                            XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                            XR_SWAPCHAIN_USAGE_MUTABLE_FORMAT_BIT;
    XR_CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain));
    REQUIRE(swapchain != XR_NULL_HANDLE);
    XR_CHECK(xrDestroySwapchain(swapchain));
    createInfo.format = 70;
    createInfo.arraySize = 1;

    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.createFlags = 0;
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_FEATURE_UNSUPPORTED);
    CHECK(swapchain == XR_NULL_HANDLE);

    swapchain = reinterpret_cast<XrSwapchain>(static_cast<uintptr_t>(0x1));
    createInfo.format = 252; // MTLPixelFormatDepth32Float, advertised by the runtime.
    createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    CHECK(xrCreateSwapchain(context.session, &createInfo, &swapchain) ==
          XR_ERROR_FEATURE_UNSUPPORTED);
    CHECK(swapchain == XR_NULL_HANDLE);
}

TEST_CASE("Distinct swapchains can be created and destroyed concurrently",
          "[runtime][swapchain][threading]")
{
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    const int64_t format = SelectColorSwapchainFormat(context.session);
    constexpr size_t threadCount = 4;
    constexpr size_t iterations = 8;
    std::array<XrResult, threadCount> results{};
    results.fill(XR_SUCCESS);
    std::atomic<size_t> ready{0};
    std::atomic_bool start{false};
    std::array<std::thread, threadCount> threads;

    for (size_t threadIndex = 0; threadIndex < threadCount; ++threadIndex)
    {
        threads[threadIndex] = std::thread([&, threadIndex] {
            ready.fetch_add(1, std::memory_order_release);
            while (!start.load(std::memory_order_acquire))
            {
                std::this_thread::yield();
            }

            for (size_t iteration = 0; iteration < iterations; ++iteration)
            {
                XrSwapchainCreateInfo createInfo = {XR_TYPE_SWAPCHAIN_CREATE_INFO};
                createInfo.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
                                        XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
                createInfo.format = format;
                createInfo.sampleCount = 1;
                createInfo.width = 16;
                createInfo.height = 16;
                createInfo.faceCount = 1;
                createInfo.arraySize = 1;
                createInfo.mipCount = 1;
                XrSwapchain swapchain = XR_NULL_HANDLE;
                results[threadIndex] =
                    xrCreateSwapchain(context.session, &createInfo, &swapchain);
                if (results[threadIndex] != XR_SUCCESS)
                {
                    return;
                }
                results[threadIndex] = xrDestroySwapchain(swapchain);
                if (results[threadIndex] != XR_SUCCESS)
                {
                    return;
                }
            }
        });
    }

    while (ready.load(std::memory_order_acquire) != threadCount)
    {
        std::this_thread::yield();
    }
    start.store(true, std::memory_order_release);
    for (auto& thread : threads)
    {
        thread.join();
    }
    for (const XrResult result : results)
    {
        CHECK(result == XR_SUCCESS);
    }
}

// xrRequestExitSession racing the first xrEndFrame: EndFrame clears frameBegun_ and then advances the
// session state, so without one lock around both transition paths an exit request landing in that
// window could emit STOPPING and then be overwritten back to SYNCHRONIZED, leaving xrEndSession to
// fail with XR_ERROR_SESSION_NOT_STOPPING. Every interleaving must still reach STOPPING and end.
TEST_CASE("EndSession waits for a haptics call still using the streaming server",
          "[runtime][actions][haptics][loopback]")
{
    const bool tcp = GENERATE(false, true);
    CAPTURE(tcp);

    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig(tcp ? "usb_adb" : "wifi");

    // Hold every haptics send on the live server for 1 s, and end the session inside that window,
    // so the call is always still using the server when xrEndSession stops it. CI runners can take
    // several hundred milliseconds per frame to reach STOPPING, so the window must cover a few frames.
    setenv("OXRSYS_TEST_SEND_HAPTICS_DELAY_US", "1000000", 1);
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    unsetenv("OXRSYS_TEST_SEND_HAPTICS_DELAY_US");
    XrPath handPaths[2] = {context.Path("/user/hand/left"), context.Path("/user/hand/right")};

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "haptics", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Haptics", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction hapticAction = XR_NULL_HANDLE;
    XrActionCreateInfo hapticCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    hapticCreateInfo.actionType = XR_ACTION_TYPE_VIBRATION_OUTPUT;
    hapticCreateInfo.countSubactionPaths = 2;
    hapticCreateInfo.subactionPaths = handPaths;
    std::strncpy(hapticCreateInfo.actionName, "haptic_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(hapticCreateInfo.localizedActionName, "Haptic Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &hapticCreateInfo, &hapticAction));

    XrActionSuggestedBinding bindings[] = {
        {hapticAction, context.Path("/user/hand/left/output/haptic")},
        {hapticAction, context.Path("/user/hand/right/output/haptic")},
    };
    XrInteractionProfileSuggestedBinding suggestedBindings = {XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
    suggestedBindings.suggestedBindings = bindings;
    suggestedBindings.countSuggestedBindings = 2;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));
    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    LoopbackTrackingPeer peer(tcp);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    // Haptics follow each hand's active interaction profiles, which come from its streamed controller.
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
    packet.leftControllerRot[3] = 1.0f;
    packet.rightControllerRot[3] = 1.0f;

    XrHapticActionInfo hapticActionInfo = {XR_TYPE_HAPTIC_ACTION_INFO};
    hapticActionInfo.action = hapticAction;
    hapticActionInfo.subactionPath = handPaths[1];
    XrHapticVibration vibration = {XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = 0.5f;
    vibration.duration = 20'000'000;
    vibration.frequency = 160.0f;

    // Wait until the client is connected and a haptics command reaches it.
    oxr::protocol::HapticsCommand command = {};
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received && std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        PumpTrackingFrame(context.session);
        const XrResult result = xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                                      reinterpret_cast<XrHapticBaseHeader*>(&vibration));
        if (result == XR_SUCCESS)
        {
            received = peer.ReadHaptics(command, std::chrono::milliseconds(50));
        }
    }
    REQUIRE(received);

    XrSessionState lastState = XR_SESSION_STATE_UNKNOWN;
    auto drainStates = [&]() {
        XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
        {
            if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
            {
                lastState = reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state;
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
    };
    drainStates();
    REQUIRE(lastState == XR_SESSION_STATE_FOCUSED);

    // A second app thread sends haptics; it passes the FOCUSED check and is held on the live server.
    vibration.amplitude = 0.75f;
    std::atomic<bool> hapticsStarted{false};
    std::atomic<bool> hapticsReturned{false};
    XrResult hapticsResult = XR_ERROR_RUNTIME_FAILURE;
    std::thread hapticsThread([&] {
        hapticsStarted.store(true, std::memory_order_release);
        hapticsResult = xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                              reinterpret_cast<XrHapticBaseHeader*>(&vibration));
        hapticsReturned.store(true, std::memory_order_release);
    });
    while (!hapticsStarted.load(std::memory_order_acquire))
    {
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    // Meanwhile the render thread exits and ends the session while the haptics call is in flight.
    XR_CHECK(xrRequestExitSession(context.session));
    for (int frame = 0; frame < 8 && lastState != XR_SESSION_STATE_STOPPING; ++frame)
    {
        peer.SendTracking(packet, sizeof(packet));
        PumpTrackingFrame(context.session);
        drainStates();
    }
    const bool reachedStopping = lastState == XR_SESSION_STATE_STOPPING;
    const bool hapticsReturnedBeforeEnd = hapticsReturned.load(std::memory_order_acquire);
    const XrResult endResult = reachedStopping ? xrEndSession(context.session) : XR_ERROR_SESSION_NOT_STOPPING;
    hapticsThread.join();
    REQUIRE(reachedStopping);
    REQUIRE_FALSE(hapticsReturnedBeforeEnd);
    CHECK(endResult == XR_SUCCESS);
    CHECK(hapticsResult == XR_SUCCESS);

    // The server was stopped only after the in-flight call finished with it, so the command arrived.
    REQUIRE(peer.ReadHaptics(command, std::chrono::seconds(2)));
    CHECK(command.hand == 1);
    CHECK_THAT(command.amplitude, WithinAbs(0.75f, 0.0001f));
}

TEST_CASE("RequestExitSession racing the first frame submission still reaches STOPPING", "[runtime][loader]")
{
    // Hold the frame-driven READY -> SYNCHRONIZED step for 2 ms after its branch is chosen, and send the
    // exit request 1 ms into that window, so the bad interleaving happens every time.
    setenv("OXRSYS_TEST_ENDFRAME_ADVANCE_DELAY_US", "2000", 1);
    for (int iteration = 0; iteration < 10; ++iteration)
    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});

        XrSessionState lastState = XR_SESSION_STATE_UNKNOWN;
        bool sawStopping = false;
        bool regressed = false;
        auto drainStates = [&]() {
            XrEventDataBuffer event = {XR_TYPE_EVENT_DATA_BUFFER};
            while (xrPollEvent(context.instance, &event) == XR_SUCCESS)
            {
                if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
                {
                    lastState = reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state;
                    regressed = regressed || (sawStopping && lastState != XR_SESSION_STATE_STOPPING);
                    sawStopping = sawStopping || lastState == XR_SESSION_STATE_STOPPING;
                }
                event = {XR_TYPE_EVENT_DATA_BUFFER};
            }
        };
        drainStates();

        XrFrameState frameState = {XR_TYPE_FRAME_STATE};
        XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
        XR_CHECK(xrBeginFrame(context.session, nullptr));
        XrFrameEndInfo endInfo = {XR_TYPE_FRAME_END_INFO};
        endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        endInfo.displayTime = frameState.predictedDisplayTime;

        std::atomic<bool> go{false};
        XrResult exitResult = XR_ERROR_RUNTIME_FAILURE;
        std::thread exiter([&] {
            while (!go.load(std::memory_order_acquire))
            {
            }
            std::this_thread::sleep_for(std::chrono::microseconds(1000));
            exitResult = xrRequestExitSession(context.session);
        });
        go.store(true, std::memory_order_release);
        CHECK(xrEndFrame(context.session, &endInfo) == XR_SUCCESS);
        exiter.join();
        CHECK(exitResult == XR_SUCCESS);

        // An app ends the session as soon as it sees STOPPING. If the race emitted STOPPING, the state
        // must not have regressed after it, and xrEndSession must succeed right away.
        sawStopping = false;
        regressed = false;
        drainStates();
        if (sawStopping)
        {
            CHECK_FALSE(regressed);
            CHECK(xrEndSession(context.session) == XR_SUCCESS);
            continue;
        }
        // Otherwise the exit request landed after the transition: a rendering session advances one
        // state per frame, so keep the loop running until STOPPING, then end.
        for (int frame = 0; frame < 8 && lastState != XR_SESSION_STATE_STOPPING; ++frame)
        {
            XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
            XR_CHECK(xrBeginFrame(context.session, nullptr));
            endInfo.displayTime = frameState.predictedDisplayTime;
            XR_CHECK(xrEndFrame(context.session, &endInfo));
            drainStates();
        }
        REQUIRE(lastState == XR_SESSION_STATE_STOPPING);
        CHECK(xrEndSession(context.session) == XR_SUCCESS);
    }
    unsetenv("OXRSYS_TEST_ENDFRAME_ADVANCE_DELAY_US");
}

// Haptics are sent from the application's threads while the runtime also writes stream config records,
// so every USB control record must reach the client whole.
TEST_CASE("Concurrent haptic feedback keeps USB control records whole", "[runtime][actions][haptics][loopback]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb");

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrPath handPaths[2] = {context.Path("/user/hand/left"), context.Path("/user/hand/right")};

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "haptics", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Haptics", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction hapticAction = XR_NULL_HANDLE;
    XrActionCreateInfo hapticCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    hapticCreateInfo.actionType = XR_ACTION_TYPE_VIBRATION_OUTPUT;
    hapticCreateInfo.countSubactionPaths = 2;
    hapticCreateInfo.subactionPaths = handPaths;
    std::strncpy(hapticCreateInfo.actionName, "haptic_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(hapticCreateInfo.localizedActionName, "Haptic Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &hapticCreateInfo, &hapticAction));

    XrActionSuggestedBinding bindings[] = {
        {hapticAction, context.Path("/user/hand/left/output/haptic")},
        {hapticAction, context.Path("/user/hand/right/output/haptic")},
    };
    XrInteractionProfileSuggestedBinding suggestedBindings = {XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
    suggestedBindings.suggestedBindings = bindings;
    suggestedBindings.countSuggestedBindings = 2;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));
    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    LoopbackTrackingPeer peer(true);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
    packet.leftControllerRot[3] = 1.0f;
    packet.rightControllerRot[3] = 1.0f;

    XrHapticVibration vibration = {XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = 0.5f;
    vibration.duration = 20'000'000;
    XrHapticActionInfo hapticActionInfo = {XR_TYPE_HAPTIC_ACTION_INFO};
    hapticActionInfo.action = hapticAction;
    hapticActionInfo.subactionPath = handPaths[0];

    oxr::protocol::HapticsCommand command = {};
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received && std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        PumpTrackingFrame(context.session);
        if (xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                  reinterpret_cast<XrHapticBaseHeader*>(&vibration)) == XR_SUCCESS)
        {
            received = peer.ReadHaptics(command, std::chrono::milliseconds(50));
        }
    }
    REQUIRE(received);

    constexpr int kAppliesPerHand = 1000;
    std::atomic_int failedApplies{0};
    auto applyFromThread = [&](XrPath hand) {
        XrHapticActionInfo info = {XR_TYPE_HAPTIC_ACTION_INFO};
        info.action = hapticAction;
        info.subactionPath = hand;
        for (int i = 0; i < kAppliesPerHand; ++i)
        {
            if (xrApplyHapticFeedback(context.session, &info,
                                      reinterpret_cast<const XrHapticBaseHeader*>(&vibration)) != XR_SUCCESS)
            {
                failedApplies.fetch_add(1);
            }
        }
    };
    std::thread left(applyFromThread, handPaths[0]);
    std::thread right(applyFromThread, handPaths[1]);

    // ReadHaptics refuses a record whose header is not a record header, which is what a header and a
    // payload interleaved from two threads produce.
    int commands = 0;
    while (peer.ReadHaptics(command, std::chrono::milliseconds(500)))
    {
        ++commands;
    }
    left.join();
    right.join();
    CHECK(failedApplies.load() == 0);
    CHECK(commands >= 2 * kAppliesPerHand);
}

TEST_CASE("Haptic feedback reaches the connected headset client", "[runtime][actions][haptics][loopback]")
{
    const bool tcp = GENERATE(false, true);
    CAPTURE(tcp);

    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig(tcp ? "usb_adb" : "wifi");

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrPath handPaths[2] = {context.Path("/user/hand/left"), context.Path("/user/hand/right")};

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "haptics", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Haptics", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    XrAction hapticAction = XR_NULL_HANDLE;
    XrActionCreateInfo hapticCreateInfo = {XR_TYPE_ACTION_CREATE_INFO};
    hapticCreateInfo.actionType = XR_ACTION_TYPE_VIBRATION_OUTPUT;
    hapticCreateInfo.countSubactionPaths = 2;
    hapticCreateInfo.subactionPaths = handPaths;
    std::strncpy(hapticCreateInfo.actionName, "haptic_action", XR_MAX_ACTION_NAME_SIZE);
    std::strncpy(hapticCreateInfo.localizedActionName, "Haptic Action", XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
    XR_CHECK(xrCreateAction(actionSet, &hapticCreateInfo, &hapticAction));

    XrActionSuggestedBinding bindings[] = {
        {hapticAction, context.Path("/user/hand/left/output/haptic")},
        {hapticAction, context.Path("/user/hand/right/output/haptic")},
    };
    XrInteractionProfileSuggestedBinding suggestedBindings = {XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
    suggestedBindings.suggestedBindings = bindings;
    suggestedBindings.countSuggestedBindings = 2;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));
    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    LoopbackTrackingPeer peer(tcp);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    // Haptics follow each hand's active interaction profiles, which come from its streamed controller.
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
    packet.leftControllerRot[3] = 1.0f;
    packet.rightControllerRot[3] = 1.0f;

    XrHapticActionInfo hapticActionInfo = {XR_TYPE_HAPTIC_ACTION_INFO};
    hapticActionInfo.action = hapticAction;
    hapticActionInfo.subactionPath = handPaths[1];
    XrHapticVibration vibration = {XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = 0.5f;
    vibration.duration = 20'000'000;
    vibration.frequency = 160.0f;

    oxr::protocol::HapticsCommand command = {};
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received && std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        PumpTrackingFrame(context.session);
        const XrResult result = xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                                      reinterpret_cast<XrHapticBaseHeader*>(&vibration));
        if (result == XR_SUCCESS)
        {
            received = peer.ReadHaptics(command, std::chrono::milliseconds(50));
        }
    }
    REQUIRE(received);
    CHECK(command.hand == 1);
    CHECK_THAT(command.amplitude, WithinAbs(0.5f, 0.0001f));
    CHECK_THAT(command.durationMs, WithinAbs(20.0f, 0.0001f));
    CHECK_THAT(command.frequency, WithinAbs(160.0f, 0.0001f));

    hapticActionInfo.subactionPath = XR_NULL_PATH;
    XR_CHECK(xrStopHapticFeedback(context.session, &hapticActionInfo));
    std::set<uint8_t> stoppedHands;
    while (stoppedHands.size() < 2 && peer.ReadHaptics(command, std::chrono::seconds(2)))
    {
        if (command.amplitude == 0.0f)
        {
            stoppedHands.insert(command.hand);
        }
    }
    CHECK(stoppedHands == std::set<uint8_t>{0, 1});
}

// Unreal Engine and OpenComposite create one vibration action per hand without subaction paths and pass
// XR_NULL_PATH, so each call must reach the hand its action is bound to and no other.
TEST_CASE("Haptic feedback reaches only the hands its action is bound to", "[runtime][actions][haptics][loopback]")
{
    const bool tcp = GENERATE(false, true);
    CAPTURE(tcp);

    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig(tcp ? "usb_adb" : "wifi");

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    XrPath handPaths[2] = {context.Path("/user/hand/left"), context.Path("/user/hand/right")};

    XrActionSet actionSet = XR_NULL_HANDLE;
    XrActionSetCreateInfo actionSetCreateInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strncpy(actionSetCreateInfo.actionSetName, "haptics", XR_MAX_ACTION_SET_NAME_SIZE);
    std::strncpy(actionSetCreateInfo.localizedActionSetName, "Haptics", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE);
    XR_CHECK(xrCreateActionSet(context.instance, &actionSetCreateInfo, &actionSet));

    auto createHapticAction = [&](const char* name, uint32_t countSubactionPaths) {
        XrAction action = XR_NULL_HANDLE;
        XrActionCreateInfo createInfo = {XR_TYPE_ACTION_CREATE_INFO};
        createInfo.actionType = XR_ACTION_TYPE_VIBRATION_OUTPUT;
        createInfo.countSubactionPaths = countSubactionPaths;
        createInfo.subactionPaths = handPaths;
        std::strncpy(createInfo.actionName, name, XR_MAX_ACTION_NAME_SIZE);
        std::strncpy(createInfo.localizedActionName, name, XR_MAX_LOCALIZED_ACTION_NAME_SIZE);
        XR_CHECK(xrCreateAction(actionSet, &createInfo, &action));
        return action;
    };
    const XrAction leftAction = createHapticAction("left_haptic", 0);
    const XrAction rightAction = createHapticAction("right_haptic", 0);
    // Declares both hands, but is bound only to the left one.
    const XrAction leftBoundAction = createHapticAction("left_bound_haptic", 2);

    XrActionSuggestedBinding bindings[] = {
        {leftAction, context.Path("/user/hand/left/output/haptic")},
        {rightAction, context.Path("/user/hand/right/output/haptic")},
        {leftBoundAction, context.Path("/user/hand/left/output/haptic")},
    };
    XrInteractionProfileSuggestedBinding suggestedBindings = {XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    suggestedBindings.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
    suggestedBindings.suggestedBindings = bindings;
    suggestedBindings.countSuggestedBindings = 3;
    XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggestedBindings));
    XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attachInfo.countActionSets = 1;
    attachInfo.actionSets = &actionSet;
    XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));

    LoopbackTrackingPeer peer(tcp);
    oxr::protocol::TrackingPacket packet = {};
    packet.headOrientation[3] = 1.0f;
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_CONTROLLER_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
    packet.leftControllerRot[3] = 1.0f;
    packet.rightControllerRot[3] = 1.0f;

    XrHapticActionInfo hapticActionInfo = {XR_TYPE_HAPTIC_ACTION_INFO};
    hapticActionInfo.action = leftAction;
    XrHapticVibration vibration = {XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = 0.5f;
    vibration.duration = 20'000'000;

    oxr::protocol::HapticsCommand command = {};
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received && std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        PumpTrackingFrame(context.session);
        const XrResult result = xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                                      reinterpret_cast<XrHapticBaseHeader*>(&vibration));
        if (result == XR_SUCCESS)
        {
            received = peer.ReadHaptics(command, std::chrono::milliseconds(50));
        }
    }
    REQUIRE(received);
    CHECK(command.hand == 0);

    // The hands of the commands that arrive until the peer is quiet for 200 ms; command keeps the last one.
    auto readHands = [&] {
        std::vector<uint8_t> hands;
        while (peer.ReadHaptics(command, std::chrono::milliseconds(200)))
        {
            hands.push_back(command.hand);
        }
        return hands;
    };
    // Applies repeated while waiting may still be in flight; all of them are for the left hand.
    for (uint8_t hand : readHands())
    {
        CHECK(hand == 0);
    }

    hapticActionInfo.action = rightAction;
    XR_CHECK(xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                   reinterpret_cast<XrHapticBaseHeader*>(&vibration)));
    CHECK(readHands() == std::vector<uint8_t>{1});
    XR_CHECK(xrStopHapticFeedback(context.session, &hapticActionInfo));
    CHECK(readHands() == std::vector<uint8_t>{1});
    CHECK(command.amplitude == 0.0f);
    hapticActionInfo.action = leftAction;
    XR_CHECK(xrStopHapticFeedback(context.session, &hapticActionInfo));
    CHECK(readHands() == std::vector<uint8_t>{0});
    CHECK(command.amplitude == 0.0f);

    hapticActionInfo.action = leftBoundAction;
    XR_CHECK(xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                   reinterpret_cast<XrHapticBaseHeader*>(&vibration)));
    CHECK(readHands() == std::vector<uint8_t>{0});
    hapticActionInfo.subactionPath = handPaths[1];
    XR_CHECK(xrApplyHapticFeedback(context.session, &hapticActionInfo,
                                   reinterpret_cast<XrHapticBaseHeader*>(&vibration)));
    CHECK(readHands().empty());
}

TEST_CASE("XR_EXT_local_floor extension can be enabled on OpenXR 1.0 instances", "[runtime][loader][spaces]")
{
    const char* enabledExtensions[] = {
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_LOCAL_FLOOR_EXTENSION_NAME,
    };

    XrInstanceCreateInfo createInfo = {XR_TYPE_INSTANCE_CREATE_INFO};
    std::strncpy(createInfo.applicationInfo.applicationName, "oxrsys_ext_local_floor_test",
                 XR_MAX_APPLICATION_NAME_SIZE);
    createInfo.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 57);
    createInfo.enabledExtensionCount = 2;
    createInfo.enabledExtensionNames = enabledExtensions;

    XrInstance instance = XR_NULL_HANDLE;
    XR_CHECK(xrCreateInstance(&createInfo, &instance));
    XR_CHECK(xrDestroyInstance(instance));
}

TEST_CASE("xrNegotiateLoaderRuntimeInterface accepts OpenXR 1.1 minimum API version", "[runtime][loader]")
{
    const char* manifestPath = std::getenv("XR_RUNTIME_JSON");
    REQUIRE(manifestPath != nullptr);
    const std::filesystem::path dylibPath =
        std::filesystem::path(manifestPath).parent_path() / "liboxrsys-runtime.dylib";

    void* handle = dlopen(dylibPath.c_str(), RTLD_NOW | RTLD_NOLOAD);
    bool shouldClose = false;
    if (handle == nullptr)
    {
        handle = dlopen(dylibPath.c_str(), RTLD_NOW);
        shouldClose = (handle != nullptr);
    }
    REQUIRE(handle != nullptr);

    auto negotiate = reinterpret_cast<PFN_xrNegotiateLoaderRuntimeInterface>(
        dlsym(handle, "xrNegotiateLoaderRuntimeInterface"));
    REQUIRE(negotiate != nullptr);

    XrNegotiateLoaderInfo loaderInfo = {};
    loaderInfo.structType = XR_LOADER_INTERFACE_STRUCT_LOADER_INFO;
    loaderInfo.structVersion = XR_LOADER_INFO_STRUCT_VERSION;
    loaderInfo.structSize = sizeof(XrNegotiateLoaderInfo);
    loaderInfo.minInterfaceVersion = XR_CURRENT_LOADER_RUNTIME_VERSION;
    loaderInfo.maxInterfaceVersion = XR_CURRENT_LOADER_RUNTIME_VERSION;
    loaderInfo.minApiVersion = XR_MAKE_VERSION(1, 1, 0);
    loaderInfo.maxApiVersion = XR_MAKE_VERSION(1, 1, 1023);

    XrNegotiateRuntimeRequest runtimeRequest = {};
    runtimeRequest.structType = XR_LOADER_INTERFACE_STRUCT_RUNTIME_REQUEST;
    runtimeRequest.structVersion = XR_RUNTIME_INFO_STRUCT_VERSION;
    runtimeRequest.structSize = sizeof(XrNegotiateRuntimeRequest);

    CHECK(negotiate(&loaderInfo, &runtimeRequest) == XR_SUCCESS);
    CHECK(runtimeRequest.runtimeApiVersion == XR_CURRENT_API_VERSION);
    CHECK(runtimeRequest.getInstanceProcAddr != nullptr);

    loaderInfo.minApiVersion = XR_MAKE_VERSION(1, 2, 0);
    loaderInfo.maxApiVersion = XR_MAKE_VERSION(1, 2, 1023);
    CHECK(negotiate(&loaderInfo, &runtimeRequest) == XR_ERROR_INITIALIZATION_FAILED);

    if (shouldClose)
    {
        dlclose(handle);
    }
}

TEST_CASE("Hand tracking validates createInfo fields and rejects invalid tracker handles", "[runtime][hand][validation]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_TRACKING_EXTENSION_NAME,
    });

    auto createHandTracker = reinterpret_cast<PFN_xrCreateHandTrackerEXT>(
        GetProc(context.instance, "xrCreateHandTrackerEXT"));
    auto destroyHandTracker = reinterpret_cast<PFN_xrDestroyHandTrackerEXT>(
        GetProc(context.instance, "xrDestroyHandTrackerEXT"));
    auto locateHandJoints = reinterpret_cast<PFN_xrLocateHandJointsEXT>(
        GetProc(context.instance, "xrLocateHandJointsEXT"));

    XrHandTrackerEXT tracker = XR_NULL_HANDLE;
    XrHandTrackerCreateInfoEXT createInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    createInfo.hand = XR_HAND_LEFT_EXT;
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

    // Invalid session handle
    CHECK(createHandTracker(XR_NULL_HANDLE, &createInfo, &tracker) == XR_ERROR_HANDLE_INVALID);

    // Invalid structure type
    createInfo.type = XR_TYPE_UNKNOWN;
    CHECK(createHandTracker(context.session, &createInfo, &tracker) == XR_ERROR_VALIDATION_FAILURE);
    createInfo.type = XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT;

    // Invalid hand enum
    createInfo.hand = static_cast<XrHandEXT>(99);
    CHECK(createHandTracker(context.session, &createInfo, &tracker) == XR_ERROR_VALIDATION_FAILURE);
    createInfo.hand = XR_HAND_LEFT_EXT;

    // Unsupported handJointSet
    createInfo.handJointSet = XR_HAND_JOINT_SET_HAND_WITH_FOREARM_ULTRALEAP;
    CHECK(createHandTracker(context.session, &createInfo, &tracker) == XR_ERROR_VALIDATION_FAILURE);
    createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

    // Invalid tracker handle in xrLocateHandJointsEXT must return XR_ERROR_HANDLE_INVALID
    std::array<XrHandJointLocationEXT, XR_HAND_JOINT_COUNT_EXT> jointLocations = {};
    XrHandJointLocationsEXT locations = {XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = static_cast<uint32_t>(jointLocations.size());
    locations.jointLocations = jointLocations.data();

    XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    locateInfo.baseSpace = context.localSpace;
    locateInfo.time = 1;

    CHECK(locateHandJoints(XR_NULL_HANDLE, &locateInfo, &locations) == XR_ERROR_HANDLE_INVALID);

    XR_CHECK(createHandTracker(context.session, &createInfo, &tracker));
    XR_CHECK(destroyHandTracker(tracker));
    CHECK(locateHandJoints(tracker, &locateInfo, &locations) == XR_ERROR_HANDLE_INVALID);
}

TEST_CASE("Hand tracking preserves per-joint orientations and validity masks across reference spaces",
          "[runtime][hand][loopback]")
{
    RuntimeSessionContext context({
        XR_KHR_METAL_ENABLE_EXTENSION_NAME,
        XR_EXT_HAND_TRACKING_EXTENSION_NAME,
    });

    auto createHandTracker = reinterpret_cast<PFN_xrCreateHandTrackerEXT>(
        GetProc(context.instance, "xrCreateHandTrackerEXT"));
    auto destroyHandTracker = reinterpret_cast<PFN_xrDestroyHandTrackerEXT>(
        GetProc(context.instance, "xrDestroyHandTrackerEXT"));
    auto locateHandJoints = reinterpret_cast<PFN_xrLocateHandJointsEXT>(
        GetProc(context.instance, "xrLocateHandJointsEXT"));

    XrReferenceSpaceCreateInfo spaceInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
    XrSpace stageSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &stageSpace));

    spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    XrSpace viewSpace = XR_NULL_HANDLE;
    XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &viewSpace));

    XrHandTrackerCreateInfoEXT leftInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    leftInfo.hand = XR_HAND_LEFT_EXT;
    leftInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
    XrHandTrackerEXT leftTracker = XR_NULL_HANDLE;
    XR_CHECK(createHandTracker(context.session, &leftInfo, &leftTracker));

    XrHandTrackerCreateInfoEXT rightInfo = {XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
    rightInfo.hand = XR_HAND_RIGHT_EXT;
    rightInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
    XrHandTrackerEXT rightTracker = XR_NULL_HANDLE;
    XR_CHECK(createHandTracker(context.session, &rightInfo, &rightTracker));

    struct Quat
    {
        float x, y, z, w;
    };
    auto makeAxisAngle = [](float ax, float ay, float az, float rad) -> Quat {
        const float inv = 1.0f / std::sqrt(ax * ax + ay * ay + az * az);
        const float s = std::sin(rad * 0.5f);
        return {ax * inv * s, ay * inv * s, az * inv * s, std::cos(rad * 0.5f)};
    };
    auto mulQuat = [](Quat a, Quat b) -> Quat {
        return {
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        };
    };
    auto conjQuat = [](Quat q) -> Quat { return {-q.x, -q.y, -q.z, q.w}; };
    auto angleDeg = [](Quat a, XrQuaternionf b) -> float {
        const float na = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
        const float nb = std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z + b.w * b.w);
        const float dot = std::min(1.0f, std::fabs((a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w) / (na * nb)));
        return 2.0f * std::acos(dot) * (180.0f / 3.14159265358979323846f);
    };

    const Quat headYaw90 = makeAxisAngle(0.0f, 1.0f, 0.0f, 1.5707963f);
    const Quat headYaw90Inv = conjQuat(headYaw90);

    LoopbackTrackingPeer peer(false);
    oxr::protocol::TrackingPacket packet = {};
    packet.headPosition[0] = 1.0f;
    packet.headPosition[1] = 1.6f;
    packet.headPosition[2] = -2.0f;
    packet.headOrientation[0] = headYaw90.x;
    packet.headOrientation[1] = headYaw90.y;
    packet.headOrientation[2] = headYaw90.z;
    packet.headOrientation[3] = headYaw90.w;
    packet.trackingFlags = oxr::protocol::TRACKING_FLAG_LEFT_HAND_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_RIGHT_HAND_ACTIVE |
                           oxr::protocol::TRACKING_FLAG_HAND_JOINT_ORIENTATIONS_VALID;

    constexpr uint32_t kAllMask = (1u << oxr::protocol::HAND_JOINT_COUNT) - 1u;
    constexpr uint32_t kPartialMask = kAllMask & ~(0x1Fu << XR_HAND_JOINT_LITTLE_METACARPAL_EXT);
    packet.leftHandJointValidMask = kAllMask;
    packet.rightHandJointValidMask = kPartialMask;

    std::array<Quat, oxr::protocol::HAND_JOINT_COUNT> leftWorld{};
    std::array<Quat, oxr::protocol::HAND_JOINT_COUNT> rightWorld{};
    for (uint32_t i = 0; i < oxr::protocol::HAND_JOINT_COUNT; ++i)
    {
        leftWorld[i] = mulQuat(
            makeAxisAngle(0.0f, 1.0f, 0.0f, 0.1f * static_cast<float>(i % 4)),
            makeAxisAngle(1.0f, 0.0f, 0.0f, -0.35f * static_cast<float>(i % 5)));
        rightWorld[i] = mulQuat(
            makeAxisAngle(0.0f, 0.0f, 1.0f, 0.25f * static_cast<float>(i % 3)),
            makeAxisAngle(1.0f, 0.0f, 0.0f, -0.40f * static_cast<float>(i % 5)));

        packet.leftHandJoints[i][0] = 0.8f + 0.01f * static_cast<float>(i);
        packet.leftHandJoints[i][1] = 1.3f;
        packet.leftHandJoints[i][2] = -2.3f;
        packet.leftHandJoints[i][3] = 0.012f;
        packet.leftHandJointOrientations[i] = oxr::protocol::PackSmallestThreeQuaternion(
            leftWorld[i].x, leftWorld[i].y, leftWorld[i].z, leftWorld[i].w);

        packet.rightHandJoints[i][0] = 1.2f + 0.01f * static_cast<float>(i);
        packet.rightHandJoints[i][1] = 1.3f;
        packet.rightHandJoints[i][2] = -2.3f;
        packet.rightHandJoints[i][3] = 0.012f;
        packet.rightHandJointOrientations[i] = oxr::protocol::PackSmallestThreeQuaternion(
            rightWorld[i].x, rightWorld[i].y, rightWorld[i].z, rightWorld[i].w);
    }

    std::array<XrHandJointLocationEXT, XR_HAND_JOINT_COUNT_EXT> joints = {};
    XrHandJointLocationsEXT locations = {XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    locations.jointCount = static_cast<uint32_t>(joints.size());
    locations.jointLocations = joints.data();

    XrTime sampleTime = 1;
    bool received = false;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline)
    {
        peer.SendTracking(packet, sizeof(packet));
        sampleTime = PumpTrackingFrame(context.session);
        XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        locateInfo.baseSpace = stageSpace;
        locateInfo.time = sampleTime;
        XR_CHECK(locateHandJoints(leftTracker, &locateInfo, &locations));
        if (locations.isActive == XR_TRUE)
        {
            received = true;
            break;
        }
    }
    REQUIRE(received);

    // STAGE space: exact per-joint orientations matching world space (distinct from palm).
    for (uint32_t i = 0; i < XR_HAND_JOINT_COUNT_EXT; ++i)
    {
        CHECK((joints[i].locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0);
        CHECK(angleDeg(leftWorld[i], joints[i].pose.orientation) < 0.25f);
    }
    CHECK(angleDeg(leftWorld[XR_HAND_JOINT_PALM_EXT],
                   joints[XR_HAND_JOINT_INDEX_DISTAL_EXT].pose.orientation) > 30.0f);

    // LOCAL and VIEW spaces: transformed by inv(headYaw90).
    for (XrSpace space : {context.localSpace, viewSpace})
    {
        XrHandJointsLocateInfoEXT locateInfo = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        locateInfo.baseSpace = space;
        locateInfo.time = sampleTime;
        XR_CHECK(locateHandJoints(leftTracker, &locateInfo, &locations));
        REQUIRE(locations.isActive == XR_TRUE);
        for (uint32_t i = 0; i < XR_HAND_JOINT_COUNT_EXT; ++i)
        {
            const Quat expected = mulQuat(headYaw90Inv, leftWorld[i]);
            CHECK(angleDeg(expected, joints[i].pose.orientation) < 0.25f);
        }
    }

    // Right hand partial mask: little finger joints (21..25) must have locationFlags == 0.
    XrHandJointsLocateInfoEXT rightLocate = {XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    rightLocate.baseSpace = stageSpace;
    rightLocate.time = sampleTime;
    XR_CHECK(locateHandJoints(rightTracker, &rightLocate, &locations));
    REQUIRE(locations.isActive == XR_TRUE);
    for (uint32_t i = 0; i < XR_HAND_JOINT_COUNT_EXT; ++i)
    {
        if (i >= XR_HAND_JOINT_LITTLE_METACARPAL_EXT)
        {
            CHECK(joints[i].locationFlags == 0);
            CHECK(joints[i].radius == 0.0f);
        }
        else
        {
            CHECK((joints[i].locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT) != 0);
            CHECK(angleDeg(rightWorld[i], joints[i].pose.orientation) < 0.25f);
        }
    }

    XR_CHECK(destroyHandTracker(rightTracker));
    XR_CHECK(destroyHandTracker(leftTracker));
    XR_CHECK(xrDestroySpace(viewSpace));
    XR_CHECK(xrDestroySpace(stageSpace));
}

TEST_CASE("Streaming transport modes expose expected Wi-Fi and USB ADB failover listeners",
          "[runtime][transport][loopback]")
{
    auto udpDiscoveryResponds = []() -> bool {
        const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0)
        {
            return false;
        }
        sockaddr_in addr = {};
        addr.sin_len = sizeof(addr);
        addr.sin_family = AF_INET;
        addr.sin_port = htons(oxr::protocol::CONTROL_PORT);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0)
        {
            close(fd);
            return false;
        }
        const auto request = oxr::protocol::MessageType::DiscoveryRequest;
        bool receivedAnnounce = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!receivedAnnounce && std::chrono::steady_clock::now() < deadline)
        {
            (void)send(fd, &request, sizeof(request), 0);
            pollfd descriptor = {fd, POLLIN, 0};
            if (poll(&descriptor, 1, 100) > 0)
            {
                std::array<uint8_t, sizeof(oxr::protocol::ServerAnnounce)> buf = {};
                const ssize_t n = recv(fd, buf.data(), buf.size(), 0);
                if (n == static_cast<ssize_t>(buf.size()) &&
                    buf[0] == static_cast<uint8_t>(oxr::protocol::MessageType::ServerAnnounce))
                {
                    receivedAnnounce = true;
                }
            }
        }
        close(fd);
        return receivedAnnounce;
    };

    auto usbTcpControlRefused = []() -> bool {
        const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0)
        {
            return false;
        }
        sockaddr_in addr = {};
        addr.sin_len = sizeof(addr);
        addr.sin_family = AF_INET;
        addr.sin_port = htons(oxr::protocol::CONTROL_PORT);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        const bool refused = connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0;
        close(fd);
        return refused;
    };

    RuntimeConfigRestore restoreConfig;

    {
        WriteRuntimeTransportConfig("wifi");
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CHECK(udpDiscoveryResponds());
        CHECK(usbTcpControlRefused());
    }

    for (const char* usbMode : {"usb_adb", "usb_ncm"})
    {
        CAPTURE(usbMode);
        WriteRuntimeTransportConfig(usbMode);
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CHECK(udpDiscoveryResponds());
        LoopbackTrackingPeer tcpPeer(true);
        tcpPeer.Disconnect();
        CHECK(tcpPeer.WaitForDisconnect());
    }
}

namespace
{

struct NetworkSocket
{
    std::string address;
    uint16_t port = 0;
    int type = 0;
};

// Every IPv4 and IPv6 socket this process holds, with its local address. The runtime runs in here.
std::vector<NetworkSocket> NetworkSockets()
{
    std::array<proc_fdinfo, 1024> descriptors;
    const int bytes = proc_pidinfo(getpid(), PROC_PIDLISTFDS, 0, descriptors.data(), sizeof(descriptors));
    REQUIRE(bytes > 0);
    REQUIRE(static_cast<size_t>(bytes) < sizeof(descriptors));
    std::vector<NetworkSocket> sockets;
    for (size_t i = 0; i < bytes / sizeof(proc_fdinfo); ++i)
    {
        if (descriptors[i].proc_fdtype != PROX_FDTYPE_SOCKET) continue;
        const int fd = descriptors[i].proc_fd;
        sockaddr_storage address = {};
        socklen_t size = sizeof(address);
        NetworkSocket entry;
        socklen_t typeSize = sizeof(entry.type);
        if (getsockname(fd, reinterpret_cast<sockaddr*>(&address), &size) != 0 ||
            (address.ss_family != AF_INET && address.ss_family != AF_INET6) ||
            getsockopt(fd, SOL_SOCKET, SO_TYPE, &entry.type, &typeSize) != 0)
        {
            continue;
        }
        char text[INET6_ADDRSTRLEN] = {};
        const auto* v4 = reinterpret_cast<const sockaddr_in*>(&address);
        const auto* v6 = reinterpret_cast<const sockaddr_in6*>(&address);
        const bool isV4 = address.ss_family == AF_INET;
        inet_ntop(address.ss_family, isV4 ? static_cast<const void*>(&v4->sin_addr) : &v6->sin6_addr,
                  text, sizeof(text));
        entry.address = text;
        entry.port = ntohs(isV4 ? v4->sin_port : v6->sin6_port);
        sockets.push_back(entry);
    }
    return sockets;
}

void CheckOnlyLoopbackTcp()
{
    for (const NetworkSocket& socket : NetworkSockets())
    {
        CAPTURE(socket.address, socket.port, socket.type);
        CHECK(socket.address == "127.0.0.1");
        CHECK(socket.type == SOCK_STREAM);
    }
}

// Counts discovery beacons, which the runtime also sends to 127.0.0.1.
class BeaconListener
{
public:
    BeaconListener() : socket_(::socket(AF_INET, SOCK_DGRAM, 0))
    {
        REQUIRE(socket_ >= 0);
        sockaddr_in address = {};
        address.sin_len = sizeof(address);
        address.sin_family = AF_INET;
        address.sin_port = htons(oxr::protocol::DISCOVERY_PORT);
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        REQUIRE(bind(socket_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
    }
    ~BeaconListener() { close(socket_); }
    BeaconListener(const BeaconListener&) = delete;
    BeaconListener& operator=(const BeaconListener&) = delete;

    // The server sends a beacon about once a second while it waits for a headset.
    bool Receives(std::chrono::milliseconds timeout)
    {
        pollfd descriptor = {socket_, POLLIN, 0};
        return poll(&descriptor, 1, static_cast<int>(timeout.count())) > 0;
    }

private:
    int socket_ = -1;
};

std::vector<in_addr> LanAddresses()
{
    std::vector<in_addr> addresses;
    ifaddrs* interfaces = nullptr;
    REQUIRE(getifaddrs(&interfaces) == 0);
    for (const ifaddrs* entry = interfaces; entry != nullptr; entry = entry->ifa_next)
    {
        if (entry->ifa_addr != nullptr && entry->ifa_addr->sa_family == AF_INET &&
            (entry->ifa_flags & IFF_UP) != 0 && (entry->ifa_flags & IFF_LOOPBACK) == 0)
        {
            addresses.push_back(reinterpret_cast<const sockaddr_in*>(entry->ifa_addr)->sin_addr);
        }
    }
    freeifaddrs(interfaces);
    return addresses;
}

// True when a TCP connection to the address opens. A firewall in stealth mode drops a refused
// attempt instead of answering it, so silence counts as refused.
bool AcceptsTcp(in_addr target, uint16_t port)
{
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(fd >= 0);
    REQUIRE(fcntl(fd, F_SETFL, O_NONBLOCK) == 0);
    sockaddr_in address = {};
    address.sin_len = sizeof(address);
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr = target;
    (void)connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address));
    pollfd descriptor = {fd, POLLOUT, 0};
    (void)poll(&descriptor, 1, 300);
    sockaddr_in peer = {};
    socklen_t size = sizeof(peer);
    const bool connected = getpeername(fd, reinterpret_cast<sockaddr*>(&peer), &size) == 0;
    close(fd);
    return connected;
}

// This Mac's addresses on other interfaces where a listener on all interfaces can be reached, so a
// failed connection to them means that the runtime is not listening there.
std::vector<in_addr> ReachableLanAddresses()
{
    const int listener = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(listener >= 0);
    int enabled = 1;
    REQUIRE(setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled)) == 0);
    sockaddr_in any = {};
    any.sin_len = sizeof(any);
    any.sin_family = AF_INET;
    any.sin_port = htons(oxr::protocol::CONTROL_PORT);
    any.sin_addr.s_addr = htonl(INADDR_ANY);
    REQUIRE(bind(listener, reinterpret_cast<const sockaddr*>(&any), sizeof(any)) == 0);
    REQUIRE(listen(listener, 8) == 0);
    std::vector<in_addr> addresses = LanAddresses();
    std::erase_if(addresses, [](in_addr address) {
        return !AcceptsTcp(address, oxr::protocol::CONTROL_PORT);
    });
    close(listener);
    return addresses;
}

bool LoopbackUdpRefused(uint16_t port)
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    REQUIRE(fd >= 0);
    timeval timeout = {2, 0};
    REQUIRE(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in address = {};
    address.sin_len = sizeof(address);
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
    const auto request = oxr::protocol::MessageType::DiscoveryRequest;
    REQUIRE(send(fd, &request, sizeof(request), 0) == static_cast<ssize_t>(sizeof(request)));
    uint8_t reply = 0;
    const bool refused = recv(fd, &reply, sizeof(reply), 0) < 0 && errno == ECONNREFUSED;
    close(fd);
    return refused;
}

int ConnectLoopbackTcp(uint16_t port, int receiveBytes = 0)
{
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    REQUIRE(fd >= 0);
    if (receiveBytes > 0)
    {
        REQUIRE(setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receiveBytes, sizeof(receiveBytes)) == 0);
    }
    timeval timeout = {2, 0};
    REQUIRE(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in address = {};
    address.sin_len = sizeof(address);
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    REQUIRE(connect(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
    return fd;
}

void SubmitProjectionFrame(const RuntimeSessionContext& context, XrSwapchain swapchain)
{
    uint32_t imageIndex = 0;
    XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
    XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    waitInfo.timeout = XR_INFINITE_DURATION;
    XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
    XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));

    XrCompositionLayerProjectionView views[2] = {};
    for (auto& view : views)
    {
        view.type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
        view.pose.orientation.w = 1.0f;
        view.fov = {-0.5f, 0.5f, 0.5f, -0.5f};
        view.subImage.swapchain = swapchain;
        view.subImage.imageRect.extent = {16, 16};
    }
    XrCompositionLayerProjection projection = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    projection.space = context.localSpace;
    projection.viewCount = 2;
    projection.views = views;
    const auto* layer = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projection);
    XrFrameState frameState = {XR_TYPE_FRAME_STATE};
    XR_CHECK(xrWaitFrame(context.session, nullptr, &frameState));
    XR_BEGIN_FRAME_CHECK(xrBeginFrame(context.session, nullptr));
    XrFrameEndInfo endInfo = {XR_TYPE_FRAME_END_INFO};
    endInfo.displayTime = frameState.predictedDisplayTime;
    endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    endInfo.layerCount = 1;
    endInfo.layers = &layer;
    XR_CHECK(xrEndFrame(context.session, &endInfo));
}

// Reads whole records without blocking for longer than the socket's receive timeout.
bool ReadVideoRecord(int fd, oxr::protocol::TcpRecordHeader& header, std::vector<uint8_t>& payload)
{
    if (recv(fd, &header, sizeof(header), MSG_WAITALL) != static_cast<ssize_t>(sizeof(header)) ||
        header.magic != oxr::protocol::TCP_RECORD_MAGIC ||
        header.payloadSize > oxr::protocol::TCP_MAX_RECORD_PAYLOAD)
    {
        return false;
    }
    payload.resize(header.payloadSize);
    return payload.empty() || recv(fd, payload.data(), payload.size(), MSG_WAITALL) ==
                                  static_cast<ssize_t>(payload.size());
}

std::string RuntimeStatusText()
{
    std::ifstream status(RuntimeConfigPath().parent_path() / "runtime_status.json");
    return {std::istreambuf_iterator<char>(status), std::istreambuf_iterator<char>()};
}

} // namespace

TEST_CASE("usb_only streams to a USB ADB client without any network socket",
          "[runtime][transport][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\nwifi_peer_to_peer = true\n");
    const std::vector<in_addr> lanAddresses = ReachableLanAddresses();
    if (lanAddresses.empty())
    {
        WARN("No reachable LAN address; only the bind addresses are checked");
    }
    {
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CheckOnlyLoopbackTcp();
        std::set<uint16_t> ports;
        for (const NetworkSocket& socket : NetworkSockets())
        {
            ports.insert(socket.port);
        }
        CHECK(ports == std::set<uint16_t>{oxr::protocol::VIDEO_PORT, oxr::protocol::TRACKING_PORT,
                                          oxr::protocol::CONTROL_PORT, oxr::protocol::SPATIAL_PORT});

        for (uint16_t port = oxr::protocol::DISCOVERY_PORT; port <= oxr::protocol::SPATIAL_PORT; ++port)
        {
            CAPTURE(port);
            CHECK(LoopbackUdpRefused(port));
            for (const in_addr& address : lanAddresses)
            {
                CHECK_FALSE(AcceptsTcp(address, port));
            }
        }

        {
            BeaconListener beacon;
            CHECK_FALSE(beacon.Receives(std::chrono::milliseconds(2500)));
        }

        // As on the headset: the video channel first, then control, tracking and ClientConnect.
        const int video = ConnectLoopbackTcp(oxr::protocol::VIDEO_PORT);
        LoopbackTrackingPeer peer(true);
        oxr::protocol::TrackingPacket tracking = {};
        tracking.headOrientation[3] = 1.0f;
        const XrSwapchain swapchain =
            CreateColorSwapchain(context.session, SelectColorSwapchainFormat(context.session));
        bool videoStarted = false;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!videoStarted && std::chrono::steady_clock::now() < deadline)
        {
            peer.SendTracking(tracking, sizeof(tracking));
            SubmitProjectionFrame(context, swapchain);
            pollfd descriptor = {video, POLLIN, 0};
            if (poll(&descriptor, 1, 0) > 0)
            {
                oxr::protocol::TcpRecordHeader header = {};
                std::vector<uint8_t> payload;
                REQUIRE(ReadVideoRecord(video, header, payload));
                videoStarted = header.type == oxr::protocol::TcpRecordType::VideoNal &&
                               payload.size() > sizeof(oxr::protocol::TcpVideoNalHeader);
            }
        }
        CHECK(videoStarted);
        CheckOnlyLoopbackTcp();

        peer.Disconnect();
        CHECK(peer.WaitForDisconnect());
        close(video);
        XR_CHECK(xrDestroySwapchain(swapchain));
        // Losing the client restarts discovery when Wi-Fi is on.
        BeaconListener beacon;
        CHECK_FALSE(beacon.Receives(std::chrono::milliseconds(2500)));
    }
}

TEST_CASE("usb_only refuses to stream over any other transport", "[runtime][transport][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    // develop knows no "auto": an unknown transport falls back to "wifi", which is refused too.
    for (const auto& [transport, used] : std::vector<std::pair<const char*, const char*>>{
             {"wifi", "wifi"}, {"usb_ncm", "usb_ncm"}, {"auto", "wifi"}})
    {
        CAPTURE(transport);
        WriteRuntimeTransportConfig(transport, "usb_only = true\nwifi_peer_to_peer = true\n");
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CHECK(NetworkSockets().empty());
        CHECK(RuntimeStatusText().find(std::string("\"last_error\": \"usb_only needs transport = \\\"usb_adb\\\", "
                                                   "but transport is \\\"") +
                                       used + "\\\"") != std::string::npos);
        PumpTrackingFrame(context.session);
    }
    // A start that is allowed clears the error.
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    CHECK(RuntimeStatusText().find("\"last_error\": \"\"") != std::string::npos);
}

TEST_CASE("usb_adb keeps Wi-Fi failover and discovery while usb_only is off",
          "[runtime][transport][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    for (const char* setting : {"", "usb_only = false\n"})
    {
        CAPTURE(setting);
        WriteRuntimeTransportConfig("usb_adb", setting);
        BeaconListener beacon;
        RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
        CHECK(beacon.Receives(std::chrono::milliseconds(2500)));
        std::set<uint16_t> openUdpPorts;
        for (const NetworkSocket& socket : NetworkSockets())
        {
            if (socket.type == SOCK_DGRAM && socket.address == "0.0.0.0")
            {
                openUdpPorts.insert(socket.port);
            }
        }
        CHECK(openUdpPorts.count(oxr::protocol::CONTROL_PORT) == 1);
        CHECK(openUdpPorts.count(oxr::protocol::TRACKING_PORT) == 1);
    }
}

// Explicit manual gate only. Requires the connected USB Quest and allows
// it to remember this Mac. Reuse the same isolated HOME for repeat runs.
TEST_CASE("A physical USB Quest confirms the Link control session without video",
          "[.quest-usb-control]")
{
    RuntimeConfigRestore restoreConfig;
    const auto path = RuntimeConfigPath();
    std::filesystem::create_directories(path.parent_path());
    {
        std::ofstream file(path);
        file << "[streaming]\nprotocol = \"link_emulation\"\n[logging]\nfile_logging = false\n";
        REQUIRE(file.good());
    }

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    auto confirmed = std::chrono::steady_clock::time_point{};
    while (std::chrono::steady_clock::now() < deadline)
    {
        PumpTrackingFrame(context.session);
        std::ifstream status(path.parent_path() / "runtime_status.json");
        const std::string json{std::istreambuf_iterator<char>(status), std::istreambuf_iterator<char>()};
        REQUIRE(json.find("\"state\": \"streaming\"") == std::string::npos);
        if (json.find("\"link_phase\": \"disco_connected\"") != std::string::npos)
        {
            REQUIRE(json.find("\"waiting_for_client\": true") != std::string::npos);
            if (confirmed == std::chrono::steady_clock::time_point{})
                confirmed = std::chrono::steady_clock::now();
            if (std::chrono::steady_clock::now() - confirmed >= std::chrono::seconds(6))
                return; // Longer than the control session's clock timeout.
        }
        else
            REQUIRE(confirmed == std::chrono::steady_clock::time_point{});
    }
    FAIL("No sustained USB pre-stream session was confirmed");
}

TEST_CASE("Wired Link starts an opaque session without the OXRSys listeners",
          "[runtime][transport][link]")
{
    // Use the same interface enumeration as the runtime. On composite Quest
    // devices a vendor-filtered host-device query can miss the XRSP interface.
    auto devices = IOServiceMatching(kIOUSBInterfaceClassName);
    REQUIRE(devices != nullptr);
    io_iterator_t matches = IO_OBJECT_NULL;
    REQUIRE(IOServiceGetMatchingServices(kIOMainPortDefault, devices, &matches) == kIOReturnSuccess);
    bool headset = false;
    while (io_service_t service = IOIteratorNext(matches))
    {
        const auto vendor = IORegistryEntryCreateCFProperty(service, CFSTR("idVendor"), kCFAllocatorDefault, 0);
        IOObjectRelease(service);
        if (!vendor)
            continue;
        int number = 0;
        headset = CFGetTypeID(vendor) == CFNumberGetTypeID() &&
                  CFNumberGetValue(static_cast<CFNumberRef>(vendor), kCFNumberIntType, &number) && number == 0x2833;
        CFRelease(vendor);
        if (headset)
            break;
    }
    IOObjectRelease(matches);
    if (headset)
        SKIP("Disconnect the Meta USB device before testing Link startup");

    RuntimeConfigRestore restoreConfig;
    const auto path = RuntimeConfigPath();
    std::filesystem::create_directories(path.parent_path());
    std::ofstream file(path);
    file << R"([streaming]
protocol = "link_emulation"
transport = "usb_adb"
wifi_peer_to_peer = true
passthrough_enabled = true
app_alpha_blend_passthrough = true
[logging]
file_logging = false
)";
    file.close();
    REQUIRE(file.good());
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    RuntimeSessionContext context({XR_KHR_METAL_ENABLE_EXTENSION_NAME});
    const auto modes = EnumerateBlendModes(context.instance, context.systemId);
    CHECK(modes == std::vector<XrEnvironmentBlendMode>{XR_ENVIRONMENT_BLEND_MODE_OPAQUE});
    PumpTrackingFrame(context.session);

    std::ifstream status(path.parent_path() / "runtime_status.json");
    const std::string json{std::istreambuf_iterator<char>(status), std::istreambuf_iterator<char>()};
    CHECK(json.find("\"waiting_for_client\": true") != std::string::npos);
    CHECK(json.find("\"peer_to_peer_link\": \"off\"") != std::string::npos);

    // Inspect only this process. Other apps can own these ports, and an earlier
    // loopback test may have left a TCP connection in TIME_WAIT.
    std::array<proc_fdinfo, 1024> descriptors;
    const int bytes = proc_pidinfo(getpid(), PROC_PIDLISTFDS, 0, descriptors.data(), sizeof(descriptors));
    REQUIRE(bytes > 0);
    REQUIRE(static_cast<size_t>(bytes) < sizeof(descriptors));
    for (size_t i = 0; i < bytes / sizeof(proc_fdinfo); ++i)
    {
        if (descriptors[i].proc_fdtype != PROX_FDTYPE_SOCKET) continue;
        sockaddr_in address = {};
        socklen_t size = sizeof(address);
        if (getsockname(descriptors[i].proc_fd, reinterpret_cast<sockaddr*>(&address), &size) != 0 ||
            address.sin_family != AF_INET)
        {
            continue;
        }
        const auto port = ntohs(address.sin_port);
        CAPTURE(port);
        CHECK_FALSE((port >= oxr::protocol::DISCOVERY_PORT && port <= oxr::protocol::SPATIAL_PORT));
    }
    XR_CHECK(xrRequestExitSession(context.session));
    XR_CHECK(xrEndSession(context.session));
}

namespace
{

// Collects stderr, where the runtime always logs, until Text is called.
class StderrCapture
{
public:
    StderrCapture() : file_(std::tmpfile()), saved_(dup(STDERR_FILENO))
    {
        REQUIRE(file_ != nullptr);
        REQUIRE(saved_ >= 0);
        REQUIRE(dup2(fileno(file_), STDERR_FILENO) == STDERR_FILENO);
    }
    ~StderrCapture()
    {
        Restore();
        std::fclose(file_);
    }
    StderrCapture(const StderrCapture&) = delete;
    StderrCapture& operator=(const StderrCapture&) = delete;

    std::string Text()
    {
        Restore();
        std::string text;
        std::rewind(file_);
        for (int c = std::fgetc(file_); c != EOF; c = std::fgetc(file_))
        {
            text += static_cast<char>(c);
        }
        return text;
    }

    // While the log still goes on.
    bool Contains(const std::string& wanted) const
    {
        std::string text;
        char buffer[4096];
        for (ssize_t size = 0; (size = pread(fileno(file_), buffer, sizeof(buffer), text.size())) > 0;)
        {
            text.append(buffer, static_cast<size_t>(size));
        }
        return text.find(wanted) != std::string::npos;
    }

private:
    void Restore()
    {
        if (saved_ >= 0)
        {
            std::fflush(stderr);
            dup2(saved_, STDERR_FILENO);
            close(saved_);
            saved_ = -1;
        }
    }

    FILE* file_ = nullptr;
    int saved_ = -1;
};


class LabFolder
{
public:
    explicit LabFolder(const char* runId)
    {
        std::string pattern = (std::filesystem::temp_directory_path() / "oxrsys-lab-XXXXXX").string();
        REQUIRE(mkdtemp(pattern.data()) != nullptr);
        parent_ = pattern;
        path = parent_ / runId;
        std::filesystem::create_directory(path);
        setenv("OXRSYS_LAB_DIR", path.c_str(), 1);
    }
    ~LabFolder()
    {
        unsetenv("OXRSYS_LAB_DIR");
        std::error_code ignored;
        std::filesystem::remove_all(parent_, ignored);
    }
    LabFolder(const LabFolder&) = delete;
    LabFolder& operator=(const LabFolder&) = delete;

    template <typename Record>
    std::vector<Record> Read(const char* name, lab::FileHeader& header) const
    {
        std::ifstream file(path / name, std::ios::binary);
        REQUIRE(file.read(reinterpret_cast<char*>(&header), sizeof(header)));
        CHECK(header.record_size == sizeof(Record));
        std::vector<Record> records;
        Record record;
        while (file.read(reinterpret_cast<char*>(&record), sizeof(record)))
        {
            records.push_back(record);
        }
        return records;
    }

    std::filesystem::path path;

private:
    std::filesystem::path parent_;
};

// The runtime's end of the video connection. The runtime runs in this process.
int RuntimeVideoSocket()
{
    for (int fd = 0; fd < getdtablesize(); ++fd)
    {
        sockaddr_in own = {};
        sockaddr_in peer = {};
        socklen_t ownSize = sizeof(own);
        socklen_t peerSize = sizeof(peer);
        if (getsockname(fd, reinterpret_cast<sockaddr*>(&own), &ownSize) == 0 && own.sin_family == AF_INET &&
            own.sin_port == htons(oxr::protocol::VIDEO_PORT) &&
            getpeername(fd, reinterpret_cast<sockaddr*>(&peer), &peerSize) == 0)
        {
            return fd;
        }
    }
    return -1;
}

int64_t SteadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The headset's video channel: collects what arrives until it is closed.
class VideoChannel
{
public:
    // receiveBytes: size of the headset's socket buffer, 0 for the usual one.
    explicit VideoChannel(int receiveBytes = 0)
        : socket_(ConnectLoopbackTcp(oxr::protocol::VIDEO_PORT, receiveBytes)), thread_([this] { Read(); })
    {
    }
    ~VideoChannel() { Close(); }
    VideoChannel(const VideoChannel&) = delete;
    VideoChannel& operator=(const VideoChannel&) = delete;

    void Close()
    {
        if (thread_.joinable())
        {
            closing_ = true;
            shutdown(socket_, SHUT_RDWR);
            thread_.join();
            close(socket_);
        }
    }
    size_t FramesWithVideo() const { return frames_.load(); }
    // A headset that hangs: the socket stays open, but nobody reads it.
    void StopReading() { hanging_ = true; }
    void ReadAgain() { hanging_ = false; }

    // After Close.
    std::map<int64_t, oxr::protocol::TcpRenderPose> poses; // by presentationTimeNs
    std::map<int64_t, size_t> videoBytes;
    std::map<int64_t, bool> keyframes;
    bool poseSizeChanged = false;

private:
    void Read()
    {
        oxr::protocol::TcpRecordHeader header = {};
        std::vector<uint8_t> payload;
        while (WaitForData() && ReadVideoRecord(socket_, header, payload))
        {
            if (header.type == oxr::protocol::TcpRecordType::RenderPose)
            {
                oxr::protocol::TcpRenderPose pose;
                poseSizeChanged = poseSizeChanged || payload.size() != 48;
                std::memcpy(&pose, payload.data(), std::min(payload.size(), sizeof(pose)));
                poses[pose.presentationTimeNs] = pose;
            }
            else if (header.type == oxr::protocol::TcpRecordType::VideoNal)
            {
                oxr::protocol::TcpVideoNalHeader nal;
                std::memcpy(&nal, payload.data(), sizeof(nal));
                videoBytes[nal.presentationTimeNs] += payload.size() - sizeof(nal);
                keyframes[nal.presentationTimeNs] |= (nal.flags & oxr::protocol::VIDEO_FLAG_KEYFRAME) != 0;
                frames_ = videoBytes.size();
            }
        }
    }

    bool WaitForData()
    {
        while (hanging_ && !closing_)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return !hanging_;
    }

    int socket_;
    std::atomic<bool> closing_{false};
    std::atomic<bool> hanging_{false};
    std::atomic<size_t> frames_{0};
    std::thread thread_;
};

// An app with a right hand that submits each frame at the poses that it got for it.
struct LabScene
{
    struct Frame
    {
        XrTime displayTime = 0;
        XrView views[2] = {{XR_TYPE_VIEW}, {XR_TYPE_VIEW}};
        int64_t sample = -1;     // number of the sample that the app saw, read from the hand's place
        bool handGiven = false;
    };
    // What the runtime must record for one submitted frame. Samples by number, -1 for id 0.
    struct Expected
    {
        int64_t sample = -1;
        int64_t handSample = -1;
        int64_t sentSample = -1;
        lab::SampleMatch match = lab::SampleMatch::Exact;
    };

    LabScene() : context({XR_KHR_METAL_ENABLE_EXTENSION_NAME, XR_KHR_COMPOSITION_LAYER_CYLINDER_EXTENSION_NAME})
    {
        XrReferenceSpaceCreateInfo spaceInfo = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        spaceInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
        spaceInfo.poseInReferenceSpace.orientation.w = 1.0f;
        XR_CHECK(xrCreateReferenceSpace(context.session, &spaceInfo, &stage));

        XrActionSetCreateInfo setInfo = {XR_TYPE_ACTION_SET_CREATE_INFO};
        std::strcpy(setInfo.actionSetName, "lab");
        std::strcpy(setInfo.localizedActionSetName, "lab");
        XR_CHECK(xrCreateActionSet(context.instance, &setInfo, &actionSet));
        XrActionCreateInfo actionInfo = {XR_TYPE_ACTION_CREATE_INFO};
        actionInfo.actionType = XR_ACTION_TYPE_POSE_INPUT;
        std::strcpy(actionInfo.actionName, "grip");
        std::strcpy(actionInfo.localizedActionName, "grip");
        XrAction action = XR_NULL_HANDLE;
        XR_CHECK(xrCreateAction(actionSet, &actionInfo, &action));
        const XrActionSuggestedBinding binding = {action, context.Path("/user/hand/right/input/grip/pose")};
        XrInteractionProfileSuggestedBinding suggested = {XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggested.interactionProfile = context.Path("/interaction_profiles/oculus/touch_controller");
        suggested.suggestedBindings = &binding;
        suggested.countSuggestedBindings = 1;
        XR_CHECK(xrSuggestInteractionProfileBindings(context.instance, &suggested));
        XrSessionActionSetsAttachInfo attachInfo = {XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
        attachInfo.countActionSets = 1;
        attachInfo.actionSets = &actionSet;
        XR_CHECK(xrAttachSessionActionSets(context.session, &attachInfo));
        XrActionSpaceCreateInfo actionSpaceInfo = {XR_TYPE_ACTION_SPACE_CREATE_INFO};
        actionSpaceInfo.action = action;
        actionSpaceInfo.poseInActionSpace.orientation.w = 1.0f;
        // An offset of the app's own. The records hold the grip pose without it.
        actionSpaceInfo.poseInActionSpace.position.y = 0.125f;
        XR_CHECK(xrCreateActionSpace(context.session, &actionSpaceInfo, &hand));
        swapchain = CreateColorSwapchain(context.session, SelectColorSwapchainFormat(context.session));
    }

    // The number of a sample is its hand's x in metres. Prediction moves a pose by far less than half a metre.
    void Send(LoopbackTrackingPeer& peer, int64_t firstId, float headX)
    {
        ++latest;
        oxr::protocol::TrackingPacket packet = {};
        packet.timestampNs = firstId + latest * 11'111'111;
        packet.headPosition[0] = headX;
        packet.headPosition[1] = 1.5f;
        packet.headOrientation[3] = 1.0f;
        packet.ipd = 0.06f;
        packet.trackingFlags = oxr::protocol::TRACKING_FLAG_RIGHT_CONTROLLER_ACTIVE;
        packet.rightControllerPos[0] = static_cast<float>(latest);
        packet.rightControllerPos[1] = 1.0f;
        packet.rightControllerRot[3] = 1.0f;
        peer.SendSample(packet);
        std::this_thread::sleep_for(std::chrono::milliseconds(3)); // let it arrive
    }

    Frame Wait()
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        Frame frame;
        while (true)
        {
            XrFrameState state = {XR_TYPE_FRAME_STATE};
            XR_CHECK(xrWaitFrame(context.session, nullptr, &state));
            frame.displayTime = state.predictedDisplayTime;
            if (!warm)
            {
                return frame;
            }
            // On a busy Mac the latest packet can come in after xrWaitFrame has read the poses. The hand is asked for
            // at a time that no frame has, so this does not show in the records.
            XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
            XR_CHECK(xrLocateSpace(hand, stage, frame.displayTime - 1, &location));
            if ((location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0 &&
                std::lround(location.pose.position.x) == latest)
            {
                return frame;
            }
            REQUIRE(std::chrono::steady_clock::now() < deadline);
        }
    }

    void Begin()
    {
        XR_CHECK(xrBeginFrame(context.session, nullptr));
        XrActiveActionSet active = {actionSet, XR_NULL_PATH};
        XrActionsSyncInfo syncInfo = {XR_TYPE_ACTIONS_SYNC_INFO};
        syncInfo.countActiveActionSets = 1;
        syncInfo.activeActionSets = &active;
        const XrResult result = xrSyncActions(context.session, &syncInfo);
        CHECK((result == XR_SUCCESS || result == XR_SESSION_NOT_FOCUSED));
    }

    void Locate(Frame& frame)
    {
        XrViewLocateInfo locateInfo = {XR_TYPE_VIEW_LOCATE_INFO};
        locateInfo.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        locateInfo.displayTime = frame.displayTime;
        locateInfo.space = stage;
        XrViewState state = {XR_TYPE_VIEW_STATE};
        uint32_t count = 0;
        XR_CHECK(xrLocateViews(context.session, &locateInfo, &state, 2, &count, frame.views));
        XrSpaceLocation location = {XR_TYPE_SPACE_LOCATION};
        XR_CHECK(xrLocateSpace(hand, stage, frame.displayTime, &location));
        frame.handGiven = (location.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) != 0;
        frame.sample = frame.handGiven ? std::lround(location.pose.position.x) : -1;
        lastLocated = frame.sample;
    }

    // overlay: a second layer. newImage false: the last image once more, which takes less time.
    void End(const Frame& frame, const Expected& expectedRecord,
             const XrCompositionLayerBaseHeader* overlay = nullptr, bool newImage = true)
    {
        if (newImage)
        {
            uint32_t imageIndex = 0;
            XR_CHECK(xrAcquireSwapchainImage(swapchain, nullptr, &imageIndex));
            XrSwapchainImageWaitInfo waitInfo = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
            waitInfo.timeout = XR_INFINITE_DURATION;
            XR_CHECK(xrWaitSwapchainImage(swapchain, &waitInfo));
            XR_CHECK(xrReleaseSwapchainImage(swapchain, nullptr));
        }
        XrCompositionLayerProjectionView views[2] = {};
        for (int eye = 0; eye < 2; ++eye)
        {
            views[eye].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
            views[eye].pose = frame.views[eye].pose;
            views[eye].fov = {-0.5f, 0.5f, 0.5f, -0.5f};
            views[eye].subImage.swapchain = swapchain;
            views[eye].subImage.imageRect.extent = {16, 16};
        }
        XrCompositionLayerProjection projection = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        projection.space = stage;
        projection.viewCount = 2;
        projection.views = views;
        const XrCompositionLayerBaseHeader* layers[] = {
            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projection), overlay};
        XrFrameEndInfo endInfo = {XR_TYPE_FRAME_END_INFO};
        endInfo.displayTime = frame.displayTime;
        endInfo.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        endInfo.layerCount = overlay != nullptr ? 2 : 1;
        endInfo.layers = layers;
        XR_CHECK(xrEndFrame(context.session, &endInfo));
        expected.push_back(expectedRecord);
    }

    // One frame that is submitted before the next one is asked for.
    Frame PlainFrame(LoopbackTrackingPeer& peer, int64_t firstId, float headX,
                    lab::SampleMatch match = lab::SampleMatch::Exact)
    {
        Send(peer, firstId, headX);
        Frame frame = Wait();
        Begin();
        Locate(frame);
        End(frame, {frame.sample, frame.sample, frame.sample, match});
        return frame;
    }

    // Afterwards the headset has stopped reading, data waits in the runtime's socket, and that socket takes no more:
    // the next frame is refused from its first byte on.
    void FillSocket(LoopbackTrackingPeer& peer, VideoChannel& video, int64_t firstId, int runtimeSocket)
    {
        video.StopReading();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        const auto waiting = [&] {
            int bytes = 0;
            socklen_t size = sizeof(bytes);
            REQUIRE(getsockopt(runtimeSocket, SOL_SOCKET, SO_NWRITE, &bytes, &size) == 0);
            return bytes;
        };
        int before = 0;
        do
        {
            REQUIRE(std::chrono::steady_clock::now() < deadline);
            PlainFrame(peer, firstId, static_cast<float>(latest + 1));
            std::this_thread::sleep_for(std::chrono::milliseconds(50)); // until this frame is sent
            before = waiting();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (before < 100 || waiting() != before);
        SetSendBuffer(runtimeSocket, 1);
    }

    static void SetSendBuffer(int socket, int bytes)
    {
        REQUIRE(setsockopt(socket, SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes)) == 0);
    }

    // Until video arrives, the hand is active and the prediction has settled.
    void WarmUp(LoopbackTrackingPeer& peer, const VideoChannel& video, int64_t firstId)
    {
        warm = false;
        const size_t before = video.FramesWithVideo();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (video.FramesWithVideo() < before + 10 || lastLocated != latest)
        {
            REQUIRE(std::chrono::steady_clock::now() < deadline);
            PlainFrame(peer, firstId, static_cast<float>(latest + 1));
        }
        expected.clear();
        warm = true;
    }

    RuntimeSessionContext context;
    XrSpace stage = XR_NULL_HANDLE;
    XrSpace hand = XR_NULL_HANDLE;
    XrActionSet actionSet = XR_NULL_HANDLE;
    XrSwapchain swapchain = XR_NULL_HANDLE;
    int64_t latest = 0;
    int64_t lastLocated = -1;
    bool warm = false;
    std::vector<Expected> expected; // since WarmUp
};

// High and low half both in use, and the low half with its top bit.
constexpr int64_t kFirstSampleId = 0x01234567'f0000000;

} // namespace

TEST_CASE("Lab records name the sample that each frame was drawn with", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("api-test.1");
    std::vector<LabScene::Expected> expected;
    std::map<int64_t, oxr::protocol::TcpRenderPose> poses;
    std::map<int64_t, size_t> videoBytes;
    std::map<int64_t, bool> keyframes;
    const auto idOf = [](int64_t sample) { return sample < 0 ? 0 : kFirstSampleId + sample * 11'111'111; };
    StderrCapture log;
    {
        LabScene scene;
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);

        for (int round = 0; round < 8; ++round)
        {
            scene.PlainFrame(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));

            // The app asks for the next frame's poses before it submits this one. 1.3.0 then sends the newer head
            // pose with this frame. The sample, the drawn pose and the hand must still be this frame's.
            for (bool samePlace : {false, true})
            {
                const float x = static_cast<float>(scene.latest + 1);
                for (int settle = 0; settle < 3; ++settle) // so that prediction adds nothing
                {
                    scene.PlainFrame(peer, kFirstSampleId, x,
                                     settle == 2 ? lab::SampleMatch::TieBroken : lab::SampleMatch::Unknown);
                }
                scene.Send(peer, kFirstSampleId, x);
                LabScene::Frame first = scene.Wait();
                scene.Begin();
                scene.Locate(first);
                scene.Send(peer, kFirstSampleId, samePlace ? x : x + 3.0f);
                LabScene::Frame second = scene.Wait();
                scene.Locate(second);
                REQUIRE(second.sample == first.sample + 1);
                scene.End(first, {first.sample, first.sample, second.sample, lab::SampleMatch::TieBroken});
                scene.Begin();
                scene.End(second, {second.sample, second.sample, second.sample,
                                   samePlace ? lab::SampleMatch::TieBroken : lab::SampleMatch::Exact});
            }

            // Two pose reads in one frame: the older one is drawn.
            scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
            LabScene::Frame older = scene.Wait();
            scene.Begin();
            scene.Locate(older);
            scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
            LabScene::Frame newer = scene.Wait();
            newer.displayTime = older.displayTime;
            scene.Locate(newer);
            REQUIRE(newer.sample == older.sample + 1);
            scene.End(older, {older.sample, newer.sample, newer.sample, lab::SampleMatch::Exact});
            XR_CHECK(xrBeginFrame(scene.context.session, nullptr));

            // A pose that the runtime never gave, and no hand for this displayTime.
            LabScene::Frame foreign = newer;
            foreign.displayTime += 1;
            foreign.views[0].pose.position.z += 0.01f;
            scene.End(foreign, {-1, -1, newer.sample, lab::SampleMatch::Unmatched});
        }
        expected = scene.expected;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        video.Close();
        CHECK_FALSE(video.poseSizeChanged);
        poses = video.poses;
        videoBytes = video.videoBytes;
        keyframes = video.keyframes;
    }

    lab::FileHeader header;
    std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    CHECK(std::string(header.run_id) == "api-test.1");
    CHECK(std::string(header.app_id) == "oxrsys-runtime");
    CHECK(std::string(header.commit).find_first_not_of("0123456789abcdef") >= 40); // a commit, maybe "-dirty"
    for (size_t i = 0; i < frames.size(); ++i)
    {
        REQUIRE(frames[i].seq == i);
    }
    REQUIRE(frames.size() >= expected.size());
    const std::vector<lab::MacFrame> checked(frames.end() - static_cast<ptrdiff_t>(expected.size()), frames.end());
    std::map<lab::SampleMatch, int> matches;
    size_t sent = 0;
    for (size_t i = 0; i < expected.size(); ++i)
    {
        CAPTURE(i);
        const lab::MacFrame& frame = checked[i];
        const LabScene::Expected& want = expected[i];
        CHECK(frame.sample_id == idOf(want.sample));
        CHECK(frame.hand_sample_id == idOf(want.handSample));
        if (want.match != lab::SampleMatch::Unknown) // "Unknown" stands for either, see settle
        {
            CHECK(frame.match == want.match);
        }
        ++matches[frame.match];
        // The places say the same as the ids: the hand's x is the number of its sample, without the app's offset.
        if (want.handSample >= 0)
        {
            CHECK(std::lround(frame.hand.position[0]) == want.handSample);
            CHECK(std::fabs(frame.hand.position[1] - 1.0f) < 0.05f);
        }
        else
        {
            CHECK(frame.hand.orientation[3] == 0.0f);
        }
        CHECK(std::fabs(frame.drawn_head.position[1] - 1.5f) < 0.05f);
        CHECK(std::fabs(frame.drawn_head.orientation[3] - 1.0f) < 1e-3f);
        if (want.sample >= 0)
        {
            CHECK(frame.packet_received_ns > 0);
            CHECK(frame.pose_read_ns >= frame.packet_received_ns);
            CHECK(frame.submitted_ns > frame.pose_read_ns);
            CHECK(frame.horizon_ms >= 0.0f);
            CHECK(frame.horizon_ms <= 80.0f);
        }
        else
        {
            CHECK(frame.packet_received_ns == 0);
            CHECK(frame.pose_read_ns == 0);
            CHECK(frame.horizon_ms == -1.0f);
        }
        CHECK(frame.presentation_time_us == frame.submitted_ns / 1000);
    }
    CHECK(matches[lab::SampleMatch::Exact] >= 24);
    CHECK(matches[lab::SampleMatch::TieBroken] >= 24);
    CHECK(matches[lab::SampleMatch::Unmatched] == 8);
    CHECK(matches[lab::SampleMatch::Ambiguous] == 0);

    // The line at the end of the session counts what the records hold.
    const std::string text = log.Text();
    const size_t line = text.find("LabRecorder: session end: ");
    REQUIRE(line != std::string::npos);
    CHECK(text.find("LabRecorder: session end: ", line + 1) == std::string::npos);
    unsigned count[8] = {};
    REQUIRE(std::sscanf(text.c_str() + line,
                        "LabRecorder: session end: %u frames submitted to a client, %u without a right hand for their "
                        "displayTime (the app asked for the hand %u times in all), %u with more than one "
                        "xrLocateViews, samples: %u tie_broken %u ambiguous %u unmatched %u unknown",
                        &count[0], &count[1], &count[2], &count[3], &count[4], &count[5], &count[6], &count[7]) == 8);
    const auto countIf = [&](auto condition) {
        return static_cast<unsigned>(std::count_if(frames.begin(), frames.end(), condition));
    };
    CHECK(count[0] == frames.size());
    CHECK(count[1] == countIf([](const lab::MacFrame& frame) { return frame.hand.orientation[3] == 0.0f; }));
    CHECK(count[1] >= 8);
    CHECK(count[2] > 0);
    CHECK(count[3] == 8);
    CHECK(count[4] == countIf([](const lab::MacFrame& frame) { return frame.match == lab::SampleMatch::TieBroken; }));
    CHECK(count[5] == 0);
    CHECK(count[6] == 8);
    CHECK(count[7] == countIf([](const lab::MacFrame& frame) { return frame.match == lab::SampleMatch::Unknown; }));
    CHECK(count[7] > 0); // the frames before the first packet

    // What the headset got is what the records say, for every frame since the start.
    std::map<int64_t, lab::MacFrame> byTime;
    size_t movedOn = 0;
    for (const lab::MacFrame& frame : frames)
    {
        byTime[frame.submitted_ns] = frame;
        if (frame.outcome != lab::FrameOutcome::Sent)
        {
            CHECK(videoBytes.count(frame.submitted_ns) == 0);
            continue;
        }
        ++sent;
        CHECK(frame.encode_start_ns > frame.submitted_ns); // another thread starts it
        CHECK(frame.copy_done_ns >= frame.encode_start_ns);
        CHECK(frame.encode_done_ns > frame.copy_done_ns);
        CHECK(frame.first_write_ns >= frame.encode_done_ns);
        CHECK(frame.last_write_ns > frame.first_write_ns);
        CHECK(frame.bytes > 0);
    }
    CHECK(sent >= expected.size() / 4);
    size_t sentKeyframes = 0;
    CHECK(poses.size() >= sent);
    for (const auto& [time, pose] : poses)
    {
        REQUIRE(byTime.count(time) == 1);
        const lab::MacFrame& frame = byTime[time];
        CHECK(lab::JoinId(pose.reserved, pose.reserved2) == frame.sample_id);
        CHECK(pose.frameIndex == frame.frame_index);
        CHECK(std::memcmp(pose.position, frame.sent_head.position, sizeof(pose.position)) == 0);
        CHECK(std::memcmp(pose.orientation, frame.sent_head.orientation, sizeof(pose.orientation)) == 0);
        movedOn += std::fabs(frame.sent_head.position[0] - frame.drawn_head.position[0]) > 0.5f;
        if (frame.outcome == lab::FrameOutcome::Sent)
        {
            CHECK(videoBytes[time] == frame.bytes);
            CHECK(keyframes[time] == (frame.keyframe == 1));
            sentKeyframes += frame.keyframe;
        }
    }
    CHECK(sentKeyframes > 0);
    CHECK(sentKeyframes < sent);
    CHECK(movedOn > 0); // the fault of 1.3.0 is still there, and the records show it

    const std::vector<lab::Event> events = folder.Read<lab::Event>("mac-events.labrec", header);
    REQUIRE(events.size() == 2);
    CHECK(events[0].type == lab::EventType::Connected);
    CHECK(events[1].type == lab::EventType::LocalOrigin);
    CHECK(std::fabs(events[1].pose.position[1] - 1.5f) < 0.05f);
    CHECK(events[1].time_ns > events[0].time_ns);
}

TEST_CASE("Lab records go on after a reconnect", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("reconnect");
    int64_t firstIds[2] = {kFirstSampleId, 1'000'000'000}; // the second headset start has a younger clock
    size_t framesOfClient[2] = {};
    {
        LabScene scene;
        for (int client = 0; client < 2; ++client)
        {
            VideoChannel video;
            LoopbackTrackingPeer peer(true);
            scene.WarmUp(peer, video, firstIds[client]);
            for (int i = 0; i < 10; ++i)
            {
                scene.PlainFrame(peer, firstIds[client], static_cast<float>(scene.latest + 1));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            peer.Disconnect();
            CHECK(peer.WaitForDisconnect());
            video.Close();
            for (const auto& [time, pose] : video.poses)
            {
                const int64_t id = lab::JoinId(pose.reserved, pose.reserved2);
                // No frame carries an id of the other connection.
                const int64_t steps = (id - firstIds[client]) / 11'111'111;
                CHECK((id == 0 || (steps > 0 && steps <= scene.latest &&
                                   id == firstIds[client] + steps * 11'111'111)));
                framesOfClient[client] += id != 0;
            }
            PumpTrackingFrame(scene.context.session);
        }
    }
    CHECK(framesOfClient[0] >= 10);
    CHECK(framesOfClient[1] >= 10);

    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    for (size_t i = 0; i < frames.size(); ++i)
    {
        REQUIRE(frames[i].seq == i);
        CHECK((frames[i].sample_id == 0 || frames[i].sample_id > 1'000'000'000));
    }
    std::vector<lab::EventType> types;
    for (const lab::Event& event : folder.Read<lab::Event>("mac-events.labrec", header))
    {
        CHECK(event.seq == types.size());
        types.push_back(event.type);
    }
    CHECK(types == std::vector<lab::EventType>{lab::EventType::Connected, lab::EventType::LocalOrigin,
                                               lab::EventType::Connected, lab::EventType::LocalOrigin});
}

TEST_CASE("Without a lab folder the stream is as before", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    const bool used = GENERATE(false, true);
    CAPTURE(used);
    LabFolder folder("off");
    if (used)
    {
        std::ofstream(folder.path / "mac-events.labrec") << "old"; // refused, so the same as no folder
    }
    else
    {
        unsetenv("OXRSYS_LAB_DIR");
    }
    {
        LabScene scene;
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);
        video.Close();
        CHECK_FALSE(video.poseSizeChanged);
        CHECK(video.poses.size() >= 10);
        for (const auto& [time, pose] : video.poses)
        {
            CHECK(pose.reserved == 0);
            CHECK(pose.reserved2 == 0);
        }
    }
    CHECK_FALSE(std::filesystem::exists(folder.path / "mac-frames.labrec"));
    CHECK(std::filesystem::exists(folder.path / "mac-events.labrec") == used);
}

TEST_CASE("After a write error no frame carries an old sample id", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("write-error");
    StderrCapture log;
    std::map<int64_t, oxr::protocol::TcpRenderPose> poses;
    int64_t lastBeforeTheEnd = 0;
    {
        LabScene scene;
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);

        // From now on the runtime's file for the frames refuses every write.
        int recordFile = -1;
        const std::string path = std::filesystem::canonical(folder.path / "mac-frames.labrec").string();
        for (int fd = 0; fd < getdtablesize() && recordFile < 0; ++fd)
        {
            char name[MAXPATHLEN] = {};
            recordFile = fcntl(fd, F_GETPATH, name) == 0 && path == name ? fd : -1;
        }
        REQUIRE(recordFile >= 0);
        const int readOnly = open("/dev/null", O_RDONLY);
        REQUIRE(dup2(readOnly, recordFile) == recordFile);
        close(readOnly);

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        std::vector<LabScene::Frame> recorded;
        while (!log.Contains("recording ends here"))
        {
            REQUIRE(std::chrono::steady_clock::now() < deadline);
            recorded.push_back(scene.PlainFrame(peer, kFirstSampleId, static_cast<float>(scene.latest + 1)));
        }
        lastBeforeTheEnd = scene.latest;
        REQUIRE(recorded.size() > 10);
        const LabScene::Frame old = recorded[recorded.size() - 10]; // certainly before the end
        for (int i = 0; i < 20; ++i)
        {
            scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
            LabScene::Frame frame = scene.Wait();
            scene.Begin();
            scene.Locate(frame);
            scene.End(i % 2 == 0 ? frame : old, {}); // also one whose sample was still known
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        video.Close();
        poses = video.poses;
    }
    size_t known = 0;
    size_t afterTheEnd = 0;
    for (const auto& [time, pose] : poses)
    {
        // The head's x is the number of its sample here.
        const int64_t sample = std::lround(pose.position[0]);
        const int64_t id = lab::JoinId(pose.reserved, pose.reserved2);
        CAPTURE(sample);
        CHECK((id == 0 || id == kFirstSampleId + sample * 11'111'111));
        known += id != 0;
        if (sample > lastBeforeTheEnd)
        {
            CHECK(id == 0);
            ++afterTheEnd;
        }
    }
    CHECK(known > 10);
    CHECK(afterTheEnd > 10);
}

TEST_CASE("A layer fixed to the hand does not change the recorded hand", "[runtime][lab][loopback][usb-only]")
{
    const bool cylinder = GENERATE(false, true);
    CAPTURE(cylinder);
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("hand-layer");
    std::vector<LabScene::Expected> expected;
    {
        LabScene scene;
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);

        scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
        LabScene::Frame frame = scene.Wait();
        scene.Begin();
        scene.Locate(frame);
        // The runtime has the next frame's poses when it places the layer.
        scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
        scene.Wait();

        XrSwapchainSubImage image = {};
        image.swapchain = scene.swapchain;
        image.imageRect.extent = {16, 16};
        XrCompositionLayerQuad quad = {XR_TYPE_COMPOSITION_LAYER_QUAD};
        quad.space = scene.hand;
        quad.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        quad.subImage = image;
        quad.pose.orientation.w = 1.0f;
        quad.size = {0.1f, 0.1f};
        XrCompositionLayerCylinderKHR curved = {XR_TYPE_COMPOSITION_LAYER_CYLINDER_KHR};
        curved.space = scene.hand;
        curved.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        curved.subImage = image;
        curved.pose.orientation.w = 1.0f;
        curved.radius = 1.0f;
        curved.centralAngle = 1.0f;
        curved.aspectRatio = 2.0f;
        scene.End(frame, {frame.sample, frame.sample},
                  cylinder ? reinterpret_cast<const XrCompositionLayerBaseHeader*>(&curved)
                           : reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quad));
        expected = scene.expected;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        video.Close();
    }
    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    REQUIRE_FALSE(frames.empty());
    CHECK(frames.back().sample_id == kFirstSampleId + expected.back().sample * 11'111'111);
    CHECK(frames.back().hand_sample_id == frames.back().sample_id);
    CHECK(std::lround(frames.back().hand.position[0]) == expected.back().sample);
}

TEST_CASE("The drawn head is in room space when the app draws in LOCAL", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("local");
    XrPosef leftEye = {};
    int64_t sample = -1;
    {
        LabScene scene;
        XrReferenceSpaceCreateInfo info = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        info.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
        info.poseInReferenceSpace.orientation.w = 1.0f;
        XrSpace local = XR_NULL_HANDLE;
        XR_CHECK(xrCreateReferenceSpace(scene.context.session, &info, &local));
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);
        scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
        LabScene::Frame frame = scene.Wait();
        sample = scene.latest;
        scene.Begin();
        const XrSpace room = std::exchange(scene.stage, local);
        scene.Locate(frame);
        leftEye = frame.views[0].pose;
        scene.End(frame, {});
        scene.stage = room;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        video.Close();
    }
    // LOCAL starts at the first head, 1.5 m above the floor.
    CHECK(std::fabs(leftEye.position.y) < 0.01f);
    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    REQUIRE_FALSE(frames.empty());
    const lab::MacFrame& last = frames.back();
    CHECK(last.sample_id == kFirstSampleId + sample * 11'111'111);
    for (int axis = 0; axis < 3; ++axis)
    {
        CHECK(std::fabs(last.drawn_head.position[axis] - last.sent_head.position[axis]) < 0.001f);
    }
    CHECK(std::fabs(last.drawn_head.position[1] - 1.5f) < 0.01f);
}

TEST_CASE("Lab records tell which frames were never encoded", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("bursts");
    StderrCapture log;
    std::map<int64_t, size_t> videoBytes;
    constexpr int kBursts = 30;
    constexpr int kBurst = 12;
    {
        LabScene scene;
        VideoChannel video;
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);
        for (int burst = 0; burst < kBursts; ++burst)
        {
            // All at once, so that newer frames come while older ones wait, or with enough time between them to fill
            // all places of the encoder.
            scene.Send(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
            LabScene::Frame frame;
            for (int i = 0; i < kBurst; ++i)
            {
                frame = scene.Wait();
            }
            scene.Locate(frame);
            for (int i = 0; i < kBurst; ++i)
            {
                XR_CHECK(xrBeginFrame(scene.context.session, nullptr));
                scene.End(frame, {}, nullptr, i == 0);
                if (burst % 2 == 1)
                {
                    std::this_thread::sleep_for(std::chrono::microseconds(500));
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        video.Close();
        videoBytes = video.videoBytes;
    }
    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    REQUIRE(frames.size() >= static_cast<size_t>(kBursts * kBurst));
    std::map<lab::FrameOutcome, size_t> outcomes;
    for (const lab::MacFrame& frame : frames)
    {
        ++outcomes[frame.outcome];
        CHECK(frame.outcome != lab::FrameOutcome::Unknown);
        CHECK((frame.outcome == lab::FrameOutcome::Sent) == (videoBytes.count(frame.submitted_ns) == 1));
        if (frame.outcome == lab::FrameOutcome::Replaced || frame.outcome == lab::FrameOutcome::EncodeFailed)
        {
            CHECK(frame.encode_done_ns == 0);
            CHECK(frame.first_write_ns == 0);
        }
    }
    CHECK(outcomes[lab::FrameOutcome::Replaced] > 0);
    CHECK(outcomes[lab::FrameOutcome::EncodeFailed] > 0);
    // The encoder counts what it dropped. A frame that was passed over for a newer one is not among them.
    const std::string text = log.Text();
    const size_t line = text.find("VideoEncoder: Shut down (submitted=");
    REQUIRE(line != std::string::npos);
    unsigned long submitted = 0;
    unsigned long dropped = 0;
    REQUIRE(std::sscanf(text.c_str() + line, "VideoEncoder: Shut down (submitted=%lu dropped=%lu", &submitted,
                        &dropped) == 2);
    CHECK(outcomes[lab::FrameOutcome::EncodeFailed] == dropped);
}

TEST_CASE("The first write of a lab record comes after the pose message", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("first-write");
    int64_t readAgainNs = 0;
    {
        LabScene scene;
        VideoChannel video(4096);
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);
        const int runtimeSocket = RuntimeVideoSocket();
        REQUIRE(runtimeSocket >= 0);
        scene.FillSocket(peer, video, kFirstSampleId, runtimeSocket);

        // The pose message of this frame waits for the headset, less than the 100 ms after which it is given up.
        scene.PlainFrame(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        readAgainNs = SteadyNowNs();
        LabScene::SetSendBuffer(runtimeSocket, 131072);
        video.ReadAgain();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        video.Close();
    }
    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    REQUIRE_FALSE(frames.empty());
    const lab::MacFrame& last = frames.back();
    REQUIRE(last.outcome == lab::FrameOutcome::Sent);
    CHECK(last.encode_done_ns < readAgainNs);
    CHECK(last.first_write_ns >= readAgainNs);
}

TEST_CASE("Lab records tell which frames a hanging headset did not get", "[runtime][lab][loopback][usb-only]")
{
    RuntimeConfigRestore restoreConfig;
    WriteRuntimeTransportConfig("usb_adb", "usb_only = true\n");
    LabFolder folder("hanging");
    {
        LabScene scene;
        VideoChannel video(4096);
        LoopbackTrackingPeer peer(true);
        scene.WarmUp(peer, video, kFirstSampleId);
        const int runtimeSocket = RuntimeVideoSocket();
        REQUIRE(runtimeSocket >= 0);
        scene.FillSocket(peer, video, kFirstSampleId, runtimeSocket);
        // A piece is given up after 100 ms. Until then the send queue of two frames runs over.
        for (int i = 0; i < 30; ++i)
        {
            scene.PlainFrame(peer, kFirstSampleId, static_cast<float>(scene.latest + 1));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        video.Close();
    }
    lab::FileHeader header;
    const std::vector<lab::MacFrame> frames = folder.Read<lab::MacFrame>("mac-frames.labrec", header);
    std::map<lab::FrameOutcome, size_t> outcomes;
    int64_t refusedNs = 0;
    for (const lab::MacFrame& frame : frames)
    {
        CAPTURE(frame.seq);
        ++outcomes[frame.outcome];
        CHECK(frame.outcome != lab::FrameOutcome::Unknown);
        if (frame.outcome == lab::FrameOutcome::SendFailed)
        {
            CHECK(frame.first_write_ns > 0);
            CHECK(frame.last_write_ns == 0);
            refusedNs = refusedNs == 0 ? frame.first_write_ns : std::min(refusedNs, frame.first_write_ns);
        }
        if (frame.outcome == lab::FrameOutcome::SendDropped)
        {
            CHECK(frame.encode_done_ns > 0);
            CHECK(frame.bytes > 0);
            CHECK(frame.first_write_ns == 0);
        }
    }
    CHECK(outcomes[lab::FrameOutcome::SendFailed] > 0);
    CHECK(outcomes[lab::FrameOutcome::SendDropped] > 0);
    for (const lab::MacFrame& frame : frames)
    {
        // The connection ends with the first refused piece.
        CHECK((frame.outcome != lab::FrameOutcome::Sent || frame.last_write_ns <= refusedNs));
    }
}
