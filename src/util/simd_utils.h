// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) Huawei Technologies Co., Ltd. 2023. All rights reserved.

#ifndef SIMD_UTILS
#define SIMD_UTILS

#if defined(__x86_64__)
#include "simd_x86.h"
#elif defined(__aarch64__)
#include "simd_arm.h"
#endif

#endif
