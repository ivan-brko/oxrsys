// SPDX-License-Identifier: MPL-2.0

#include <catch2/catch_test_macros.hpp>

#include "Config.h"

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <unistd.h>

TEST_CASE("Wired Link is opt-in and preserves the OXRSys transport", "[config][link]")
{
    for (const char* text : {"", "[streaming]\nprotocol = \"oxrsys\"",
                             "[streaming]\nprotocol = \"other\"",
                             "[general]\nprotocol = \"link_emulation\""})
    {
        std::istringstream input(text);
        CHECK_FALSE(ParseConfigToml(input).linkEmulation);
    }
    std::istringstream input(R"(
[streaming]
protocol = "link_emulation" # Wired Link
transport = "usb_ncm"
passthrough_enabled = true
app_alpha_blend_passthrough = true
[logging]
quest_logcat = true
)");
    const auto config = ParseConfigToml(input);
    CHECK(config.linkEmulation);
    CHECK(config.streamingTransport == "usb_ncm");
    CHECK_FALSE(config.questLogcat);
    CHECK_FALSE(config.passthroughEnabled);
    CHECK_FALSE(config.appAlphaBlendPassthrough);
}

TEST_CASE("Config parser accepts quoted presets and keeps defaults for invalid values", "[config]")
{
    std::istringstream input(R"TOML(
[general]
runtime_enabled = false

[streaming]
bitrate_mbps = 85
fov_degrees = 30
resolution_scale = 0.8
dynamic_resolution_min_scale = 0.55
refresh_rate_hz = 120
keyframe_interval_sec = 4
video_codec = "h264"
encoder_preset = "quality"
encoder_realtime = "unset"
encoder_10bit = true
encoder_helper = true
encoder_helper_path = "/opt/oxrsys/oxrsys-encoder-helper"
foveated_encoding_preset = "medium"
client_foveation_preset = "high"
client_upscaling = true
client_reprojection = "pose_warp"
abr_mode = "full"
passthrough_enabled = true
app_alpha_blend_passthrough = true
occlusion_mode = "environment_depth"
headset_audio = true
headset_audio_mute_mac = false
wifi_peer_to_peer = true

[spatial]
enabled = true
anchors = true
scene = true
persistence = true

[logging]
file_logging = false
quest_logcat = yes
)TOML");

    const ConfigValues values = ParseConfigToml(input);

    CHECK(values.runtimeEnabled == false);
    CHECK(values.bitrateMbps == 85);
    CHECK(values.fovDegrees == 100);
    CHECK(values.resolutionScale == 0.8f);
    CHECK(values.dynamicResolutionMinScale == 0.55f);
    CHECK(values.refreshRateHz == 120);
    CHECK(values.keyframeIntervalSec == 4);
    CHECK(values.videoCodec == "h264");
    CHECK(values.encoderPreset == "quality");
    CHECK(values.encoderRealtime == "unset");
    CHECK(values.encoder10Bit == true);
    CHECK(values.encoderHelperMode == "true");
    CHECK(values.encoderHelperPath == "/opt/oxrsys/oxrsys-encoder-helper");
    CHECK(values.foveatedEncodingPreset == "medium");
    CHECK(values.clientFoveationPreset == "high");
    CHECK(values.clientUpscaling == true);
    CHECK(values.clientReprojectionMode == "pose_warp");
    CHECK(values.abrMode == "full");
    CHECK(values.passthroughEnabled == true);
    CHECK(values.appAlphaBlendPassthrough == true);
    CHECK(values.occlusionMode == "environment_depth");
    CHECK(values.headsetAudio == true);
    CHECK(values.headsetAudioMuteMac == false);
    CHECK(values.wifiPeerToPeer == true);
    CHECK(values.spatialEnabled == true);
    CHECK(values.spatialAnchors == true);
    CHECK(values.spatialScene == true);
    CHECK(values.spatialPersistence == true);
    CHECK(values.streamingTransport == "wifi");
    CHECK(values.fileLogging == false);
    CHECK(values.questLogcat == true);
}

TEST_CASE("Config parser preserves provided defaults when values are malformed", "[config]")
{
    std::istringstream input(R"TOML(
[streaming]
bitrate_mbps = nope
resolution_scale = 2.0
dynamic_resolution_min_scale = 0.1
refresh_rate_hz = 144
keyframe_interval_sec = 0
video_codec = "vp9"
encoder_preset = "turbo"
encoder_realtime = false
foveated_encoding_preset = "extreme"
client_foveation_preset = "ultra"
client_reprojection = "warp_all_the_time"
abr_mode = "turbo"
mixed_reality_mode = "portal"
occlusion_mode = "magic"
)TOML");

    ConfigValues defaults;
    defaults.runtimeEnabled = false;
    defaults.bitrateMbps = 64;
    defaults.resolutionScale = 0.5f;
    defaults.dynamicResolutionMinScale = 0.45f;
    defaults.refreshRateHz = 80;
    defaults.keyframeIntervalSec = 3;
    defaults.videoCodec = "h265";
    defaults.encoderPreset = "speed";
    defaults.encoderRealtime = "unset";
    defaults.foveatedEncodingPreset = "light";
    defaults.clientFoveationPreset = "medium";
    defaults.clientUpscaling = true;
    defaults.clientReprojectionMode = "pose";
    defaults.abrMode = "bitrate";
    defaults.passthroughEnabled = true;
    defaults.appAlphaBlendPassthrough = true;
    defaults.occlusionMode = "scene_mesh";
    defaults.encoderHelperMode = "true";
    defaults.encoderHelperPath = "/opt/oxrsys/oxrsys-encoder-helper";

    const ConfigValues values = ParseConfigToml(input, defaults);

    CHECK(values.runtimeEnabled == false);
    CHECK(values.bitrateMbps == 64);
    CHECK(values.resolutionScale == 0.5f);
    CHECK(values.dynamicResolutionMinScale == 0.45f);
    CHECK(values.refreshRateHz == 80);
    CHECK(values.keyframeIntervalSec == 3);
    CHECK(values.videoCodec == "h265");
    CHECK(values.encoderPreset == "speed");
    CHECK(values.encoderRealtime == "unset");
    CHECK(values.foveatedEncodingPreset == "light");
    CHECK(values.clientFoveationPreset == "medium");
    CHECK(values.clientUpscaling == true);
    CHECK(values.clientReprojectionMode == "pose");
    CHECK(values.abrMode == "bitrate");
    CHECK(values.passthroughEnabled == true);
    CHECK(values.appAlphaBlendPassthrough == true);
    CHECK(values.occlusionMode == "scene_mesh");
    CHECK(values.encoderHelperMode == "true");
    CHECK(values.encoderHelperPath == "/opt/oxrsys/oxrsys-encoder-helper");
}

TEST_CASE("Config parser accepts render presets alongside floor calibration", "[config]")
{
    std::istringstream input(R"TOML(
[streaming]
render_device = "avp"
stage_height_offset_m = -0.25
keyframe_interval_sec = 4
)TOML");

    const ConfigValues values = ParseConfigToml(input);
    CHECK(values.renderDevice == "avp");
    CHECK(values.stageHeightOffsetM == -0.25f);
    CHECK(values.keyframeIntervalSec == 4);

    std::istringstream invalid(R"TOML(
[streaming]
render_device = "unknown"
stage_height_offset_m = 1.5
)TOML");

    const ConfigValues preserved = ParseConfigToml(invalid, values);
    CHECK(preserved.renderDevice == "avp");
    CHECK(preserved.stageHeightOffsetM == -0.25f);
}

TEST_CASE("Config parser accepts signed numbers exponents and inline numeric comments", "[config]")
{
    std::istringstream input(R"TOML(
bitrate_mbps = +85 # Mbps
fov_degrees = +110
refresh_rate_hz = +90# Hz
resolution_scale = +8e-1 # scale
dynamic_resolution_min_scale = 5.5E-1
keyframe_interval_sec = +4
client_sharpening = -0.0 # off
)TOML");

    const ConfigValues values = ParseConfigToml(input);

    CHECK(values.bitrateMbps == 85);
    CHECK(values.fovDegrees == 110);
    CHECK(values.refreshRateHz == 90);
    CHECK(values.resolutionScale == 0.8f);
    CHECK(values.dynamicResolutionMinScale == 0.55f);
    CHECK(values.keyframeIntervalSec == 4);
    CHECK(values.clientSharpening == 0.0f);
}

TEST_CASE("Floor calibration uses strict numeric parsing", "[config]")
{
    for (const char* value : {"-1", "+1", "-2.5e-1 # floor offset"})
    {
        CAPTURE(value);
        std::istringstream input(std::string("stage_height_offset_m = ") + value);
        const float expected = std::string(value) == "-1" ? -1.0f :
                               std::string(value) == "+1" ? 1.0f : -0.25f;
        CHECK(ParseConfigToml(input).stageHeightOffsetM == expected);
    }

    for (const char* value : {"", "nope", "0.5meters", "0.5 0.6", "nan", "inf",
                             "1e40", "1e-50", "-1.01", "1.01"})
    {
        CAPTURE(value);
        std::istringstream input(std::string("stage_height_offset_m = -0.25\n"
                                            "stage_height_offset_m = ") + value);
        CHECK(ParseConfigToml(input).stageHeightOffsetM == -0.25f);
    }
}

TEST_CASE("Config parser preserves defaults for malformed numeric input", "[config]")
{
    ConfigValues defaults;
    defaults.bitrateMbps = 64;
    defaults.clientSharpening = 0.25f;

    for (const char* value : {"", "nope", "+", "--85", "85Mbps", "85 90", "85.0", "85e0",
                             "2147483648", "-2147483649", "999999999999999999999999",
                             "-999999999999999999999999"})
    {
        CAPTURE(value);
        std::istringstream input(std::string("bitrate_mbps = ") + value);
        CHECK(ParseConfigToml(input, defaults).bitrateMbps == defaults.bitrateMbps);
    }

    for (const char* value : {"", "nope", ".", "+", "0.8junk", "0.8 0.9", "0.8e", "0.8f",
                             "nan", "NAN(123)", "inf", "+inf", "-inf", "1e40", "1e-50"})
    {
        CAPTURE(value);
        std::istringstream input(std::string("client_sharpening = ") + value);
        CHECK(ParseConfigToml(input, defaults).clientSharpening == defaults.clientSharpening);
    }
}

TEST_CASE("Config parser preserves the last valid number after malformed values", "[config]")
{
    std::istringstream input(R"TOML(
bitrate_mbps = 64
bitrate_mbps = 85Mbps
fov_degrees = 110
fov_degrees = 120degrees
refresh_rate_hz = 80
refresh_rate_hz = 90Hz
resolution_scale = 0.6
resolution_scale = 0.8suffix
dynamic_resolution_min_scale = 0.45
dynamic_resolution_min_scale = 0.55suffix
keyframe_interval_sec = 3
keyframe_interval_sec = 4seconds
client_sharpening = 0.25
client_sharpening = 0.8suffix
)TOML");

    const ConfigValues values = ParseConfigToml(input);

    CHECK(values.bitrateMbps == 64);
    CHECK(values.fovDegrees == 110);
    CHECK(values.refreshRateHz == 80);
    CHECK(values.resolutionScale == 0.6f);
    CHECK(values.dynamicResolutionMinScale == 0.45f);
    CHECK(values.keyframeIntervalSec == 3);
    CHECK(values.clientSharpening == 0.25f);
}

TEST_CASE("Config parser supports all 8 render_device presets and resolves base eye resolutions", "[config]")
{
    struct PresetExpectation
    {
        const char* name;
        uint32_t width;
        uint32_t height;
    };

    const PresetExpectation expectations[] = {
        {"quest1", 1440, 1600},
        {"quest2", 1440, 1584},
        {"quest3", 1512, 1680},
        {"quest3s", 1440, 1584},
        {"quest_pro", 1800, 1920},
        {"pico4", 1512, 1512},
        {"avp", 3024, 3360},
        {"custom", 1512, 1680},
    };

    for (const PresetExpectation& expectation : expectations)
    {
        CAPTURE(expectation.name);
        std::istringstream input(std::string("[streaming]\nrender_device = \"") +
                                 expectation.name + "\"\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.renderDevice == expectation.name);

        uint32_t width = 0;
        uint32_t height = 0;
        RenderBaseEyeResolution(values, width, height);
        CHECK(width == expectation.width);
        CHECK(height == expectation.height);
    }

    // Legacy quest3_native and unknown presets fall back safely to quest3.
    for (const char* invalidName : {"quest3_native", "quest4", "unknown", ""})
    {
        CAPTURE(invalidName);
        std::istringstream input(std::string("[streaming]\nrender_device = \"") +
                                 invalidName + "\"\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.renderDevice == "quest3");

        uint32_t width = 0;
        uint32_t height = 0;
        RenderBaseEyeResolution(values, width, height);
        CHECK(width == 1512);
        CHECK(height == 1680);
    }

    // An invalid default renderDevice is normalized to quest3.
    ConfigValues invalidDefaults;
    invalidDefaults.renderDevice = "quest3_native";
    std::istringstream emptyInput("");
    const ConfigValues normalized = ParseConfigToml(emptyInput, invalidDefaults);
    CHECK(normalized.renderDevice == "quest3");
}

TEST_CASE("Config parser clamps and 8-px aligns custom render dimensions", "[config]")
{
    CHECK(ConfigValues{}.customRenderWidth == 1512);
    CHECK(ConfigValues{}.customRenderHeight == 1680);

    {
        std::istringstream input(R"TOML(
[streaming]
render_device = "custom"
custom_render_width = 2160 # exact multiple of 8
custom_render_height = 2064
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.renderDevice == "custom");
        CHECK(values.customRenderWidth == 2160);
        CHECK(values.customRenderHeight == 2064);

        uint32_t width = 0;
        uint32_t height = 0;
        RenderBaseEyeResolution(values, width, height);
        CHECK(width == 2160);
        CHECK(height == 2064);
    }

    {
        // Nearest multiple of 8: 1003 -> 1000, 1004 -> 1008.
        std::istringstream input(R"TOML(
[streaming]
render_device = "custom"
custom_render_width = 1003
custom_render_height = 1004
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.customRenderWidth == 1000);
        CHECK(values.customRenderHeight == 1008);
    }

    {
        // Upper rounding boundary stays within 4096; exact 1512/1800 remain unchanged.
        std::istringstream input(R"TOML(
[streaming]
custom_render_width = 4095
custom_render_height = 4091
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.customRenderWidth == 4096);
        CHECK(values.customRenderHeight == 4088);
    }

    {
        // Values below 512 or above 4096 clamp to [512, 4096].
        std::istringstream low(R"TOML(
[streaming]
custom_render_width = 200
custom_render_height = -100
)TOML");
        const ConfigValues lowValues = ParseConfigToml(low);
        CHECK(lowValues.customRenderWidth == 512);
        CHECK(lowValues.customRenderHeight == 512);

        std::istringstream high(R"TOML(
[streaming]
custom_render_width = 8192
custom_render_height = 4097
)TOML");
        const ConfigValues highValues = ParseConfigToml(high);
        CHECK(highValues.customRenderWidth == 4096);
        CHECK(highValues.customRenderHeight == 4096);
    }

    {
        // Malformed custom dimensions preserve the last valid value.
        std::istringstream malformed(R"TOML(
[streaming]
custom_render_width = 1800
custom_render_width = 1800px
custom_render_height = 1920
custom_render_height = nope
)TOML");
        const ConfigValues values = ParseConfigToml(malformed);
        CHECK(values.customRenderWidth == 1800);
        CHECK(values.customRenderHeight == 1920);
    }

    {
        // Non-custom presets ignore custom dimensions; direct custom resolution still normalizes.
        ConfigValues values;
        values.renderDevice = "pico4";
        values.customRenderWidth = 300;
        values.customRenderHeight = 5000;
        uint32_t width = 0;
        uint32_t height = 0;
        RenderBaseEyeResolution(values, width, height);
        CHECK(width == 1512);
        CHECK(height == 1512);

        values.renderDevice = "custom";
        RenderBaseEyeResolution(values, width, height);
        CHECK(width == 512);
        CHECK(height == 4096);
    }
}

TEST_CASE("Config parser accepts the medium_plus foveated encoding preset", "[config]")
{
    std::istringstream plus(R"TOML(
[streaming]
foveated_encoding_preset = "medium_plus"
)TOML");
    CHECK(ParseConfigToml(plus).foveatedEncodingPreset == "medium_plus");
    std::istringstream unknown(R"TOML(
[streaming]
foveated_encoding_preset = "medium_minus"
)TOML");
    CHECK(ParseConfigToml(unknown).foveatedEncodingPreset == "off");
}

TEST_CASE("Config parser keeps encoder_helper tri-state with an automatic default", "[config]")
{
    // Default: the runtime decides from the measured hardware-encoder
    // availability. The explicit values stay available as debugging overrides.
    CHECK(ConfigValues{}.encoderHelperMode == "auto");

    std::istringstream automatic(R"TOML(
[streaming]
encoder_helper = "auto"
)TOML");
    CHECK(ParseConfigToml(automatic).encoderHelperMode == "auto");

    std::istringstream forcedOff(R"TOML(
[streaming]
encoder_helper = false
)TOML");
    CHECK(ParseConfigToml(forcedOff).encoderHelperMode == "false");

    // A typo must not silently flip the policy - the previous value stands.
    std::istringstream typo(R"TOML(
[streaming]
encoder_helper = "sometimes"
)TOML");
    ConfigValues defaults;
    defaults.encoderHelperMode = "true";
    CHECK(ParseConfigToml(typo, defaults).encoderHelperMode == "true");
}

TEST_CASE("Config parser migrates legacy mixed reality mode to passthrough", "[config]")
{
    std::istringstream input(R"TOML(
[streaming]
mixed_reality_mode = "alpha"
)TOML");

    const ConfigValues values = ParseConfigToml(input);
    CHECK(values.passthroughEnabled == true);
    CHECK(values.appAlphaBlendPassthrough == true);
}

TEST_CASE("Config parser lets explicit passthrough keys override legacy mixed reality mode", "[config]")
{
    std::istringstream input(R"TOML(
[streaming]
passthrough_enabled = false
app_alpha_blend_passthrough = false
mixed_reality_mode = "alpha"
)TOML");

    const ConfigValues values = ParseConfigToml(input);
    CHECK(values.passthroughEnabled == false);
    CHECK(values.appAlphaBlendPassthrough == false);
}

TEST_CASE("Config parser accepts the 3 streaming transport modes and falls back safely to wifi", "[config]")
{
    CHECK(ConfigValues{}.streamingTransport == "wifi");
    CHECK(ConfigValues{}.wifiPeerToPeer == false);

    for (const char* validTransport : {"wifi", "usb_adb", "usb_ncm"})
    {
        CAPTURE(validTransport);
        std::istringstream input(std::string("[streaming]\ntransport = \"") +
                                 validTransport + "\"\nclient_foveation_preset = \"auto\"\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.streamingTransport == validTransport);
        CHECK(values.clientFoveationPreset == "auto");
        CHECK(values.wifiPeerToPeer == false);
    }

    for (const char* invalidTransport : {"auto", "avp_usb", "unknown", ""})
    {
        CAPTURE(invalidTransport);
        std::istringstream input(std::string("[streaming]\ntransport = \"") +
                                 invalidTransport + "\"\n");
        CHECK(ParseConfigToml(input).streamingTransport == "wifi");
    }

    // An invalid default streamingTransport is normalized to wifi.
    ConfigValues invalidDefaults;
    invalidDefaults.streamingTransport = "auto";
    std::istringstream emptyInput("");
    CHECK(ParseConfigToml(emptyInput, invalidDefaults).streamingTransport == "wifi");

    // A valid provided default is preserved when the TOML value is invalid.
    ConfigValues usbDefaults;
    usbDefaults.streamingTransport = "usb_adb";
    std::istringstream malformedInput("[streaming]\ntransport = \"auto\"\n");
    CHECK(ParseConfigToml(malformedInput, usbDefaults).streamingTransport == "usb_adb");
}

TEST_CASE("Config parser leaves usb_only off only for a clear false", "[config]")
{
    const auto parse = [](const std::string& text) {
        std::istringstream input("[streaming]\n" + text + "\n");
        return ParseConfigToml(input).usbOnly;
    };
    CHECK_FALSE(ConfigValues{}.usbOnly);
    CHECK_FALSE(parse("transport = \"usb_adb\""));
    for (const char* off : {"false", "False", "0", "no", "false # Wi-Fi failover"})
    {
        CAPTURE(off);
        CHECK_FALSE(parse(std::string("usb_only = ") + off));
    }
    for (const char* on : {"true", "TRUE", "1", "yes", "true # no network", "\"true\"", "ture", ""})
    {
        CAPTURE(on);
        CHECK(parse(std::string("usb_only = ") + on));
    }
}

TEST_CASE("Without a readable settings file usb_only is on", "[config]")
{
    std::string folder = (std::filesystem::temp_directory_path() / "oxrsys-config-XXXXXX").string();
    REQUIRE(mkdtemp(folder.data()) != nullptr);
    const std::string path = folder + "/oxrsys-runtime.toml";

    ConfigValues values = ReadConfigFile(path, false);
    CHECK(values.usbOnly);
    CHECK(values.streamingTransport == "wifi");

    {
        std::ofstream file(path);
        file << "[streaming]\ntransport = \"wifi\"\n";
    }
    values = ReadConfigFile(path, true);
    CHECK_FALSE(values.usbOnly); // upstream's Wi-Fi stays available when the file asks for it
    CHECK(values.streamingTransport == "wifi");

    std::filesystem::permissions(path, std::filesystem::perms::none);
    if (std::ifstream(path).is_open())
    {
        WARN("The file stays readable without permissions (root?); the unreadable case is not checked");
    }
    else
    {
        CHECK(ReadConfigFile(path, true).usbOnly);
    }
    std::filesystem::permissions(path, std::filesystem::perms::owner_all);
    std::filesystem::remove_all(folder);
}

TEST_CASE("Config parser enables Quest logcat capture from TOML", "[config]")
{
    std::istringstream input(R"TOML(
[logging]
quest_logcat = true
)TOML");

    const ConfigValues values = ParseConfigToml(input);

    CHECK(values.questLogcat == true);
}

TEST_CASE("Config singleton initializes with bounded Quest logcat clear", "[config][logcat]")
{
    const auto start = std::chrono::steady_clock::now();
    ConfigValues values = Config::Get().GetValues();
    const auto elapsed = std::chrono::steady_clock::now() - start;

    CHECK(elapsed < std::chrono::seconds(5));
    CHECK(values.bitrateMbps >= 1);

    Config::Get().Shutdown();
}

TEST_CASE("Config parser reads pacing_thread and falls back to default", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\npacing_thread = \"realtime\"\n");
        CHECK(ParseConfigToml(input).pacingThread == "realtime");
    }
    {
        std::istringstream input("[streaming]\npacing_thread = \"fastest\"\n");
        CHECK(ParseConfigToml(input).pacingThread == "default");
    }
    {
        std::istringstream input("[streaming]\nbitrate_mbps = 50\n");
        CHECK(ParseConfigToml(input).pacingThread == "default");
    }
}

TEST_CASE("Config parser reads sample_phase, off by default, and clamps its margin", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK_FALSE(values.samplePhase);
        CHECK(values.samplePhaseMarginUs == 300);
    }
    {
        std::istringstream input("[streaming]\nsample_phase = true\nsample_phase_margin_us = 450\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.samplePhase);
        CHECK(values.samplePhaseMarginUs == 450);
    }
    {
        std::istringstream input("[streaming]\nsample_phase_margin_us = 99999\n");
        CHECK(ParseConfigToml(input).samplePhaseMarginUs == 2000);
    }
    {
        std::istringstream input("[streaming]\nsample_phase_margin_us = -5\n");
        CHECK(ParseConfigToml(input).samplePhaseMarginUs == 0);
    }
    {
        std::istringstream input("[streaming]\nsample_phase_margin_us = soon\n");
        CHECK(ParseConfigToml(input).samplePhaseMarginUs == 300);
    }
}

TEST_CASE("Config parser reads phase_sync and clamps its target", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\nbitrate_mbps = 50\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.phaseSync);
        CHECK(values.phaseSyncTargetMs == 1.5f);
    }
    {
        std::istringstream input("[streaming]\nphase_sync = false\nphase_sync_target_ms = 2.25\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK_FALSE(values.phaseSync);
        CHECK(values.phaseSyncTargetMs == 2.25f);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_ms = 40\n");
        CHECK(ParseConfigToml(input).phaseSyncTargetMs == 5.0f);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_ms = -1\n");
        CHECK(ParseConfigToml(input).phaseSyncTargetMs == 0.5f);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_ms = soon\n");
        CHECK(ParseConfigToml(input).phaseSyncTargetMs == 1.5f);
    }
}

TEST_CASE("Config parser reads phase_margin_extra_us, 0 by default, and clamps it", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\nphase_sync = true\n");
        CHECK(ParseConfigToml(input).phaseMarginExtraUs == 0);
    }
    {
        std::istringstream input("[streaming]\nphase_margin_extra_us = 750\n");
        CHECK(ParseConfigToml(input).phaseMarginExtraUs == 750);
    }
    {
        std::istringstream input("[streaming]\nphase_margin_extra_us = 99999\n");
        CHECK(ParseConfigToml(input).phaseMarginExtraUs == 5000);
    }
    {
        std::istringstream input("[streaming]\nphase_margin_extra_us = -300\n");
        CHECK(ParseConfigToml(input).phaseMarginExtraUs == 0);
    }
    {
        std::istringstream input("[streaming]\nphase_margin_extra_us = soon\n");
        CHECK(ParseConfigToml(input).phaseMarginExtraUs == 0);
    }
}

TEST_CASE("Config parser reads phase_sync_target_fixed, false by default", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\nphase_sync_target_ms = 2.0\n");
        CHECK_FALSE(ParseConfigToml(input).phaseSyncTargetFixed);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_fixed = true\n");
        CHECK(ParseConfigToml(input).phaseSyncTargetFixed);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_fixed = false\n");
        CHECK_FALSE(ParseConfigToml(input).phaseSyncTargetFixed);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_target_fixed = later\n");
        CHECK_FALSE(ParseConfigToml(input).phaseSyncTargetFixed);
    }
}

TEST_CASE("Config parser reads phase_sync_keep_over_stall, false by default", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\nphase_sync = true\n");
        CHECK_FALSE(ParseConfigToml(input).phaseSyncKeepOverStall);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_keep_over_stall = false\n");
        CHECK_FALSE(ParseConfigToml(input).phaseSyncKeepOverStall);
    }
    {
        std::istringstream input("[streaming]\nphase_sync_keep_over_stall = true\n");
        CHECK(ParseConfigToml(input).phaseSyncKeepOverStall);
    }
}

TEST_CASE("Config: a stall leaves the grid its phase only with phase_sync and the switch", "[config][pacing]")
{
    ConfigValues values;
    for (bool sync : {false, true})
    for (bool keep : {false, true})
    {
        values.phaseSync = sync;
        values.phaseSyncKeepOverStall = keep;
        CHECK(values.KeepsGridPhase() == (sync && keep));
    }
    CHECK_FALSE(ConfigValues{}.KeepsGridPhase()); // a settings file without the key
}

TEST_CASE("Config parser reads phase_sync_late_limit_us, 2000 by default, and clamps it", "[config][pacing]")
{
    auto limit = [](const char* line) {
        std::istringstream input(std::string("[streaming]\n") + line + "\n");
        return ParseConfigToml(input).phaseSyncLateLimitUs;
    };
    CHECK(limit("phase_sync = true") == 2000);
    CHECK(limit("phase_sync_late_limit_us = 3000") == 3000);
    CHECK(limit("phase_sync_late_limit_us = 0") == 500);
    CHECK(limit("phase_sync_late_limit_us = 900000") == 20000);
    CHECK(limit("phase_sync_late_limit_us = late") == 2000);
}

TEST_CASE("Config parser reads keep_gpu_steady, off by default, and it changes nothing else", "[config][gpusteady]")
{
    const auto parsed = [](const std::string& line) {
        std::istringstream input("[streaming]\nbitrate_mbps = 50\nkeep_cpu_warm_pct = 50\n" + line + "\n");
        return ParseConfigToml(input);
    };
    CHECK_FALSE(ConfigValues{}.keepGpuSteady);
    CHECK_FALSE(parsed("").keepGpuSteady);
    CHECK_FALSE(parsed("keep_gpu_steady = false").keepGpuSteady);
    CHECK_FALSE(parsed("keep_gpu_steady = maybe").keepGpuSteady);
    CHECK(parsed("keep_gpu_steady = true").keepGpuSteady);

    ConfigValues expected = parsed("");
    expected.keepGpuSteady = true;
    CHECK((parsed("keep_gpu_steady = true") == expected));

    // "auto", as TOML writes a word or bare. Nothing else turns it on, and the default stays false.
    CHECK_FALSE(ConfigValues{}.keepGpuSteadyAuto);
    CHECK_FALSE(parsed("").keepGpuSteadyAuto);
    CHECK_FALSE(parsed("keep_gpu_steady = false").keepGpuSteadyAuto);
    CHECK_FALSE(parsed("keep_gpu_steady = automatic").keepGpuSteadyAuto);
    CHECK_FALSE(parsed("keep_gpu_steady = automatic").keepGpuSteady);
    CHECK_FALSE(parsed("keep_gpu_steady = auto\nkeep_gpu_steady = true").keepGpuSteadyAuto);
    CHECK_FALSE(parsed("keep_gpu_steady = auto\nkeep_gpu_steady = false").keepGpuSteady);
    expected.keepGpuSteadyAuto = true;
    CHECK((parsed("keep_gpu_steady = auto") == expected));
    CHECK((parsed("keep_gpu_steady = \"auto\"") == expected));

    // The limit of its running time.
    CHECK(ConfigValues{}.keepGpuSteadyMinutes == 120);
    CHECK(parsed("keep_gpu_steady = true").keepGpuSteadyMinutes == 120);
    CHECK(parsed("keep_gpu_steady_minutes = 30").keepGpuSteadyMinutes == 30);
    CHECK(parsed("keep_gpu_steady_minutes = 0").keepGpuSteadyMinutes == 1);
    CHECK(parsed("keep_gpu_steady_minutes = 100000").keepGpuSteadyMinutes == 1440);
    CHECK(parsed("keep_gpu_steady_minutes = long").keepGpuSteadyMinutes == 120);
    CHECK_FALSE(parsed("keep_gpu_steady_minutes = 30").keepGpuSteady);
}

TEST_CASE("Config parser takes keyframe_interval_sec = 0 for the cable alone and refuses it otherwise",
          "[config][keyframe-on-request]")
{
    const auto parsed = [](const std::string& settings) {
        std::istringstream input("[streaming]\n" + settings);
        return ParseConfigToml(input);
    };
    const std::string cable = "transport = \"usb_adb\"\nusb_only = true\n";
    CHECK(ConfigValues{}.keyframeIntervalSec == 2);
    CHECK(parsed(cable).keyframeIntervalSec == 2);
    CHECK_FALSE(parsed(cable).keyframeIntervalRefused);

    // Before or after the lines it depends on.
    for (const std::string& settings : {cable + "keyframe_interval_sec = 0\n", "keyframe_interval_sec = 0\n" + cable})
    {
        CHECK(parsed(settings).keyframeIntervalSec == 0);
        CHECK_FALSE(parsed(settings).keyframeIntervalRefused);
    }
    // usb_adb without usb_only falls back to Wi-Fi, and usb_ncm is a network too.
    for (const std::string& link :
         {std::string(), std::string("transport = \"wifi\"\n"), std::string("transport = \"usb_adb\"\n"),
          std::string("transport = \"usb_adb\"\nusb_only = false\n"), std::string("transport = \"usb_ncm\"\n"),
          std::string("transport = \"wifi\"\nusb_only = true\n"), "protocol = \"link_emulation\"\n" + cable})
    {
        INFO(link);
        CHECK(parsed(link + "keyframe_interval_sec = 0\n").keyframeIntervalSec == 2);
        CHECK(parsed(link + "keyframe_interval_sec = 0\n").keyframeIntervalRefused);
        CHECK(parsed(link + "keyframe_interval_sec = 5\n").keyframeIntervalSec == 5);
        CHECK_FALSE(parsed(link + "keyframe_interval_sec = 5\n").keyframeIntervalRefused);
    }
    // The last line counts, and nonsense is no 0.
    CHECK(parsed(cable + "keyframe_interval_sec = 0\nkeyframe_interval_sec = 3\n").keyframeIntervalSec == 3);
    CHECK(parsed(cable + "keyframe_interval_sec = 11\n").keyframeIntervalSec == 2);
    CHECK(parsed(cable + "keyframe_interval_sec = -1\n").keyframeIntervalSec == 2);
    CHECK(parsed(cable + "keyframe_interval_sec = none\n").keyframeIntervalSec == 2);
}

TEST_CASE("Config parser reads keep_cpu_warm_pct, 0 by default, and clamps it", "[config][keepwarm]")
{
    {
        std::istringstream input("[streaming]\nphase_sync = true\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 0);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = 50\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 50);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = 1\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 1);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = 100\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 100);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = 250\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 100);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = -5\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 0);
    }
    {
        std::istringstream input("[streaming]\nkeep_cpu_warm_pct = warm\n");
        CHECK(ParseConfigToml(input).keepCpuWarmPct == 0);
    }
}

TEST_CASE("Config parser reads encoder_min_qp, 0 by default, and clamps it", "[config][encoder]")
{
    const auto parsed = [](const std::string& line) {
        std::istringstream input("[streaming]\n" + line + "\n");
        return ParseConfigToml(input).encoderMinQp;
    };
    CHECK(ConfigValues{}.encoderMinQp == 0);
    CHECK(parsed("bitrate_mbps = 50") == 0);
    CHECK(parsed("encoder_min_qp = 0") == 0);
    CHECK(parsed("encoder_min_qp = 18") == 18);
    CHECK(parsed("encoder_min_qp = 40") == 40);
    CHECK(parsed("encoder_min_qp = 51") == 40);
    CHECK(parsed("encoder_min_qp = -3") == 0);
    CHECK(parsed("encoder_min_qp = small") == 0);
}

TEST_CASE("Config parser reads send pacing windows and clamps them", "[config][pacing]")
{
    {
        std::istringstream input("[streaming]\nsend_pacing_ms = 3.5\nsend_pacing_keyframe_ms = 8\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.sendPacingMs == 3.5f);
        CHECK(values.sendPacingKeyframeMs == 8.0f);
    }
    {
        std::istringstream input("[streaming]\nsend_pacing_ms = 99\nsend_pacing_keyframe_ms = -4\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.sendPacingMs == 10.0f);
        CHECK(values.sendPacingKeyframeMs == 0.0f);
    }
    {
        std::istringstream input("[streaming]\nbitrate_mbps = 50\n");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.sendPacingMs == 0.0f); // default: burst, as before
        CHECK(values.sendPacingKeyframeMs == 0.0f);
    }
}

TEST_CASE("Send pacing preserves valid settings after malformed numbers", "[config][pacing]")
{
    for (const char* value : {"", "nope", "3.5ms", "3.5 4", "nan", "inf", "1e40"})
    {
        CAPTURE(value);
        std::istringstream input(std::string(
            "send_pacing_ms = +3.5e0 # window\n"
            "send_pacing_keyframe_ms = 8 # keyframe window\n"
            "send_pacing_ms = ") + value + "\nsend_pacing_keyframe_ms = " + value);
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.sendPacingMs == 3.5f);
        CHECK(values.sendPacingKeyframeMs == 8.0f);
    }
}

TEST_CASE("Config parser clamps dynamic_resolution_min_scale to resolution_scale", "[config]")
{
    {
        std::istringstream input(R"TOML(
[streaming]
resolution_scale = 0.50
dynamic_resolution_min_scale = 0.85
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.resolutionScale == 0.50f);
        CHECK(values.dynamicResolutionMinScale == 0.50f);
    }
    {
        // Order independent: min scale appearing before resolution_scale still clamps.
        std::istringstream input(R"TOML(
[streaming]
dynamic_resolution_min_scale = 0.90
resolution_scale = 0.45
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.resolutionScale == 0.45f);
        CHECK(values.dynamicResolutionMinScale == 0.45f);
    }
    {
        // Omitting dynamic_resolution_min_scale clamps default 0.50 down to resolution_scale.
        std::istringstream input(R"TOML(
[streaming]
resolution_scale = 0.40
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.resolutionScale == 0.40f);
        CHECK(values.dynamicResolutionMinScale == 0.40f);
    }
    {
        // Valid pair where min <= scale is preserved unchanged.
        std::istringstream input(R"TOML(
[streaming]
resolution_scale = 0.75
dynamic_resolution_min_scale = 0.50
)TOML");
        const ConfigValues values = ParseConfigToml(input);
        CHECK(values.resolutionScale == 0.75f);
        CHECK(values.dynamicResolutionMinScale == 0.50f);
    }
}

TEST_CASE("Config encoder_realtime is true by default, takes unset, and never false", "[config]")
{
    CHECK(ConfigValues{}.encoderRealtime == "true");

    std::istringstream unset("[streaming]\nencoder_realtime = \"unset\"\n");
    CHECK(ParseConfigToml(unset).encoderRealtime == "unset");

    ConfigValues unsetDefaults;
    unsetDefaults.encoderRealtime = "unset";
    std::istringstream setTrue("[streaming]\nencoder_realtime = true\n");
    CHECK(ParseConfigToml(setTrue, unsetDefaults).encoderRealtime == "true");

    for (const char* refused : {"\"false\"", "false", "\"no\"", "\"\"", "0"})
    {
        std::istringstream input(std::string("[streaming]\nencoder_realtime = ") + refused + "\n");
        CHECK(ParseConfigToml(input, unsetDefaults).encoderRealtime == "unset");
        std::istringstream again(std::string("[streaming]\nencoder_realtime = ") + refused + "\n");
        CHECK(ParseConfigToml(again).encoderRealtime == "true");
    }
}

TEST_CASE("Config encoder_renewal is off by default", "[config]")
{
    CHECK_FALSE(ConfigValues{}.encoderRenewal);
    const auto renewal = [](const std::string& line) {
        std::istringstream input("[streaming]\nencoder_realtime = \"unset\"\n" + line);
        return ParseConfigToml(input).encoderRenewal;
    };
    CHECK_FALSE(renewal("")); // as in every package before this setting
    CHECK(renewal("encoder_renewal = true\n"));
    CHECK_FALSE(renewal("encoder_renewal = false\n"));
}

TEST_CASE("Config encoder_input is bgra by default and takes only bgra or nv12", "[config]")
{
    CHECK(ConfigValues{}.encoderInput == "bgra");

    std::istringstream nv12("[streaming]\nencoder_input = \"nv12\"\n");
    CHECK(ParseConfigToml(nv12).encoderInput == "nv12");

    ConfigValues nv12Defaults;
    nv12Defaults.encoderInput = "nv12";
    std::istringstream bgra("[streaming]\nencoder_input = bgra\n");
    CHECK(ParseConfigToml(bgra, nv12Defaults).encoderInput == "bgra");

    for (const char* refused : {"\"NV12\"", "\"p010\"", "\"420v\"", "\"\"", "1"})
    {
        std::istringstream input(std::string("[streaming]\nencoder_input = ") + refused + "\n");
        CHECK(ParseConfigToml(input, nv12Defaults).encoderInput == "nv12");
        std::istringstream again(std::string("[streaming]\nencoder_input = ") + refused + "\n");
        CHECK(ParseConfigToml(again).encoderInput == "bgra");
    }
}

TEST_CASE("Config encode_sharpening is off by default, limited to 0 to 1, and refuses what is not a number", "[config][sharpening]")
{
    CHECK(ConfigValues{}.encodeSharpening == 0.0f);
    const auto parsed = [](const std::string& value, float before = 0.0f) {
        ConfigValues defaults;
        defaults.encodeSharpening = before;
        std::istringstream input("[streaming]\nencode_sharpening = " + value + "\n");
        return ParseConfigToml(input, defaults).encodeSharpening;
    };
    std::istringstream without("[streaming]\nclient_sharpening = 0.5\n");
    CHECK(ParseConfigToml(without).encodeSharpening == 0.0f);

    CHECK(parsed("0.75") == 0.75f);
    CHECK(parsed("0.5 # comment") == 0.5f);
    CHECK(parsed("1") == 1.0f);
    CHECK(parsed("0.0", 0.75f) == 0.0f);

    CHECK(parsed("1.5") == 1.0f);
    CHECK(parsed("75") == 1.0f);
    CHECK(parsed("-0.5", 0.75f) == 0.0f);

    for (const char* refused : {"strong", "\"0.5\"", "0.5x", "0,5", "nan", "inf", "true", ""})
    {
        INFO("value '" << refused << "'");
        CHECK(parsed(refused, 0.25f) == 0.25f);
        CHECK(parsed(refused) == 0.0f);
    }
}

TEST_CASE("Config: sharpening, sound and the grid over a stall each change their own value and nothing else", "[config]")
{
    // What the everyday package says about picture and pacing.
    const std::string everyday = "[streaming]\nbitrate_mbps = 50\nrefresh_rate_hz = 90\nresolution_scale = 1.0\n"
                                 "encoder_preset = \"speed\"\nencoder_realtime = \"unset\"\nencoder_input = \"nv12\"\n"
                                 "client_sharpening = 0.0\nphase_sync = true\nphase_sync_target_ms = 1.5\n"
                                 "phase_sync_target_fixed = true\nphase_margin_extra_us = 2000\n"
                                 "keep_cpu_warm_pct = 50\nsample_phase = true\n";
    const auto parse = [](const std::string& text) {
        std::istringstream input(text);
        return ParseConfigToml(input);
    };
    struct Switch
    {
        const char* off;
        const char* on;
        void (*set)(ConfigValues&);
    };
    const Switch switches[] = {
        {"encode_sharpening = 0.0\n", "encode_sharpening = 0.5\n", [](ConfigValues& v) { v.encodeSharpening = 0.5f; }},
        {"headset_audio = false\n", "headset_audio = true\n", [](ConfigValues& v) { v.headsetAudio = true; }},
        {"headset_audio_mute_mac = true\n", "headset_audio_mute_mac = false\n",
         [](ConfigValues& v) { v.headsetAudioMuteMac = false; }},
        {"phase_sync_keep_over_stall = false\n", "phase_sync_keep_over_stall = true\n",
         [](ConfigValues& v) { v.phaseSyncKeepOverStall = true; }},
        {"phase_sync_late_limit_us = 2000\n", "phase_sync_late_limit_us = 3000\n",
         [](ConfigValues& v) { v.phaseSyncLateLimitUs = 3000; }},
    };
    // A settings file from before them: all off.
    const ConfigValues today = parse(everyday);
    CHECK(today.encodeSharpening == 0.0f);
    CHECK_FALSE(today.headsetAudio);
    CHECK_FALSE(today.KeepsGridPhase());
    for (size_t on = 0; on < size_t(1) << std::size(switches); ++on)
    {
        INFO("switched on: bits " << on);
        ConfigValues expected = today;
        std::string before, after;
        for (size_t i = 0; i < std::size(switches); ++i)
        {
            const bool isOn = (on >> i & 1) != 0;
            const std::string line = isOn ? switches[i].on : switches[i].off;
            before += line;
            after = line + after;
            if (isOn)
            {
                switches[i].set(expected);
            }
        }
        CHECK((parse("[streaming]\n" + before + everyday) == expected));
        CHECK((parse(everyday + after) == expected)); // the other order
    }
}
