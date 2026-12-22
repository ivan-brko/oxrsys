// SPDX-License-Identifier: MPL-2.0
// Lets the Android headers of the NDK and the Quest client compile for macOS. Included before everything else.
#pragma once
#include <sys/cdefs.h>
#include <sys/types.h>

#define __INTRODUCED_IN(level)
#define __DEPRECATED_IN(...)
#define __REMOVED_IN(...)
#define __RENAME_IF_FILE_OFFSET64(name)
#define __ANDROID_API__ 35
#define __ANDROID_API_U__ 34
#define __ANDROID_API_V__ 35
#define __BIONIC_AVAILABILITY_GUARD(level) 1
#undef __BEGIN_DECLS
#undef __END_DECLS
#ifdef __cplusplus
#define __BEGIN_DECLS extern "C" {
#define __END_DECLS }
#else
#define __BEGIN_DECLS
#define __END_DECLS
#endif
// Bionic has gettid() in <unistd.h>, macOS has none. fake_headset.cpp gives every thread its own number.
#ifdef __cplusplus
extern "C" pid_t gettid(void);
#else
pid_t gettid(void);
#endif
