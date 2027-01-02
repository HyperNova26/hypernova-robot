// SPDX-License-Identifier: Apache-2.0
#pragma once
#define HAL_FDCAN_MODULE_ENABLED
#define USE_HAL_FDCAN_REGISTER_CALLBACKS 0U
#define assert_param(x) ((void)0)
#include "stm32g4xx_hal_fdcan.h"
#include "stm32g4xx_hal_dma.h"
