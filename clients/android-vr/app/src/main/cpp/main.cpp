// SPDX-License-Identifier: MPL-2.0

#include <android/log.h>
#include <android_native_app_glue.h>

#include "XrApp.h"
#if OXRSYS_LAB
#include "LabRun.h"
#include <chrono>
#include <unistd.h>
#endif

#define LOG_TAG "OXRSys-Android"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

#ifndef OXRSYS_BUILD
#define OXRSYS_BUILD 0
#endif
#ifndef OXRSYS_ANDROID_STABLE_RELEASE
#define OXRSYS_ANDROID_STABLE_RELEASE 0
#endif
#ifndef OXRSYS_ANDROID_BUILD_PROFILE_LABEL
#define OXRSYS_ANDROID_BUILD_PROFILE_LABEL "Unknown"
#endif

struct AppState
{
    oxr::XrApp xrApp;
    bool resumed = false;
};

static void app_handle_cmd(struct android_app* app, int32_t cmd)
{
    auto* state = (AppState*)app->userData;

    switch (cmd)
    {
    case APP_CMD_START:
        LOGI("APP_CMD_START");
        break;
    case APP_CMD_RESUME:
        LOGI("APP_CMD_RESUME");
        state->resumed = true;
        break;
    case APP_CMD_PAUSE:
        LOGI("APP_CMD_PAUSE");
        state->resumed = false;
#if OXRSYS_LAB
        lab::TheRun().RequestEnd(lab::ExitReason::SessionStopped);
#endif
        break;
    case APP_CMD_STOP:
        LOGI("APP_CMD_STOP");
        break;
    case APP_CMD_DESTROY:
        LOGI("APP_CMD_DESTROY");
        break;
    case APP_CMD_INIT_WINDOW:
        LOGI("APP_CMD_INIT_WINDOW");
        break;
    case APP_CMD_TERM_WINDOW:
        LOGI("APP_CMD_TERM_WINDOW");
        break;
    default:
        break;
    }
}

#if OXRSYS_LAB
// Ends a lab run: writes the last records, closes the activity and ends the process, so that nothing goes on afterwards.
[[noreturn]] static void EndLabRun(struct android_app* app, AppState& appState)
{
    appState.xrApp.StopForLab();
    lab::TheRun().Finish();

    // The activity has to be finished first: Android may start it again if its process just disappears.
    ANativeActivity_finish(app->activity);
    const auto giveUp = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (!app->destroyRequested && std::chrono::steady_clock::now() < giveUp)
    {
        int events;
        struct android_poll_source* source = nullptr;
        if (ALooper_pollOnce(50, nullptr, &events, (void**)&source) >= 0 && source != nullptr)
        {
            source->process(app, source);
        }
    }
    appState.xrApp.Shutdown();
    LOGI("LAB run ended");
    _exit(0);
}
#endif

void android_main(struct android_app* app)
{
    LOGI("OXRSys Android starting (build=%d profile=%s stableRelease=%d)...",
         OXRSYS_BUILD,
         OXRSYS_ANDROID_BUILD_PROFILE_LABEL,
         OXRSYS_ANDROID_STABLE_RELEASE);

    AppState appState;
#if OXRSYS_LAB
    lab::TheRun().TakeOrder(app->activity->externalDataPath);
#endif

    if (!appState.xrApp.Initialize(app))
    {
        LOGE("Failed to initialize OpenXR");
#if OXRSYS_LAB
        if (lab::TheRun().IsActive())
        {
            lab::TheRun().RequestEnd(lab::ExitReason::Other);
            EndLabRun(app, appState);
        }
#endif
        return;
    }

    // Set up app command handler AFTER OpenXR init (matching Meta SDK pattern)
    app->userData = &appState;
    app->onAppCmd = app_handle_cmd;

    LOGI("OpenXR initialized, entering main loop");

    while (!app->destroyRequested)
    {
#if OXRSYS_LAB
        if (lab::TheRun().MustEnd())
        {
            break;
        }
#endif
        // Process Android events
        // Block when not resumed and session not active (saves battery)
        // Following the exact pattern from Meta's XrCompositor_NativeActivity sample
        for (;;)
        {
            int events;
            struct android_poll_source* source;

            const int timeoutMilliseconds =
                (!appState.resumed && !appState.xrApp.IsSessionActive() &&
                 !app->destroyRequested)
#if OXRSYS_LAB
                    // The end time of a lab run is checked in this loop, so it must not sleep for long.
                    ? (lab::TheRun().IsActive() ? 100 : -1)
#else
                    ? -1
#endif
                    : 0;

            if (ALooper_pollOnce(timeoutMilliseconds, nullptr, &events, (void**)&source) < 0)
            {
                break;
            }

            if (source != nullptr)
            {
                source->process(app, source);
            }
        }

        // Run one XR frame (handles xrPollEvent + rendering)
        appState.xrApp.RunFrame();
    }

#if OXRSYS_LAB
    if (lab::TheRun().IsActive())
    {
        EndLabRun(app, appState);
    }
#endif
    appState.xrApp.Shutdown();
    LOGI("OXRSys Android stopped");
}
