#pragma once

// Ubuntu 24.04's AArch64 glibc headers enable the C23 strtol redirects when
// _GNU_SOURCE is present.  The X5 production image uses glibc 2.35 and does
// not export __isoc23_strtol/__isoc23_strtoul (introduced in glibc 2.38).
// Include features.h first, then disable only that redirect while preserving
// GNU APIs required by the producer (thread names and CPU affinity).
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <features.h>
#undef __GLIBC_USE_C2X_STRTOL
#define __GLIBC_USE_C2X_STRTOL 0
