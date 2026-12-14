// =========================================================================
//  @file    drv8313.h
//  @brief   MS8313 / DRV8313 三相无刷驱动芯片 PWM 底层驱动
//  @note    硬件约定：TIM1 CH1/2/3 中心对齐 PWM 分别接 IN1/2/3
// =========================================================================

#ifndef __DRV8313_H
#define __DRV8313_H

#include "main.h"
#include <stdint.h>

#define DRV8313_DEFAULT_MAX_DUTY  0.90f  /**< 占空比上限，保护电路 */

// UVW三相电流驱动芯片
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t           ch_u;
    uint32_t           ch_v;
    uint32_t           ch_w;
    float              max_duty;
} drv8313_t;

void drv8313_init(drv8313_t *dev, TIM_HandleTypeDef *htim, uint32_t ch_u, uint32_t ch_v, uint32_t ch_w);
void drv8313_start(drv8313_t *dev);
void drv8313_stop(drv8313_t *dev);
void drv8313_set_duty(const drv8313_t *dev, float d_u, float d_v, float d_w);

#endif /* __DRV8313_H */