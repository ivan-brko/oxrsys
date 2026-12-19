// SPDX-License-Identifier: MPL-2.0
// Linux's eventfd for the Quest client on the Mac. fake_headset.cpp makes it out of a pipe.
#pragma once
#include <stdint.h>
#define EFD_CLOEXEC 02000000
#define EFD_NONBLOCK 04000
#ifdef __cplusplus
extern "C" {
#endif
int eventfd(unsigned int initial, int flags);
#ifdef __cplusplus
}
#endif
