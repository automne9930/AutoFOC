// =========================================================================
//  @file    drv8313.c
//  @brief   MS8313 / DRV8313 三相 PWM 输出控制实现
// =========================================================================

#include "drv8313.h"

/* 私有函数 ------------------------------------------------------------------*/

// 裁切三相电输出占空比 (0,max)
static inline float clip_duty(float d, float max_duty)
{
    if (d < 0.0f)     return 0.0f;
    if (d > max_duty) return max_duty;
    return d;
}

/* 公共接口 ------------------------------------------------------------------*/

// 初始化配置TIM与PWM通道
void drv8313_init(drv8313_t *dev, TIM_HandleTypeDef *htim, uint32_t ch_u, uint32_t ch_v, uint32_t ch_w)
{
    dev->htim     = htim;   // 对应TIMx
    dev->ch_u     = ch_u;   // U相对应TIMx Channelx
    dev->ch_v     = ch_v;   // V相
    dev->ch_w     = ch_w;   // W相
    dev->max_duty = DRV8313_DEFAULT_MAX_DUTY;   // 占空比不超过90%
}

// 启动PWM
void drv8313_start(drv8313_t *dev)
{
    drv8313_set_duty(dev, 0.0f, 0.0f, 0.0f);
    HAL_TIM_PWM_Start(dev->htim, dev->ch_u);
    HAL_TIM_PWM_Start(dev->htim, dev->ch_v);
    HAL_TIM_PWM_Start(dev->htim, dev->ch_w);
}

// 停止PWM
void drv8313_stop(drv8313_t *dev)
{
    drv8313_set_duty(dev, 0.0f, 0.0f, 0.0f);
    HAL_TIM_PWM_Stop(dev->htim, dev->ch_u);
    HAL_TIM_PWM_Stop(dev->htim, dev->ch_v);
    HAL_TIM_PWM_Stop(dev->htim, dev->ch_w);
}

// 核心业务函数：输入U、V、W三相的占空比，形成SVPWM的马鞍波【单相占空比最大不超过90%】
void drv8313_set_duty(const drv8313_t *dev, float d_u, float d_v, float d_w)
{
    d_u = clip_duty(d_u, dev->max_duty);
    d_v = clip_duty(d_v, dev->max_duty);
    d_w = clip_duty(d_w, dev->max_duty);

    uint32_t arr   = __HAL_TIM_GET_AUTORELOAD(dev->htim);   // 获取ARR大小
    uint32_t ccr_u = (uint32_t)(d_u * (float)arr);
    uint32_t ccr_v = (uint32_t)(d_v * (float)arr);
    uint32_t ccr_w = (uint32_t)(d_w * (float)arr);

    /* 短暂关中断保证三相 CCR 原子更新（保留原中断状态，中断内外调用皆安全） */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    __HAL_TIM_SET_COMPARE(dev->htim, dev->ch_u, ccr_u);
    __HAL_TIM_SET_COMPARE(dev->htim, dev->ch_v, ccr_v);
    __HAL_TIM_SET_COMPARE(dev->htim, dev->ch_w, ccr_w);
    __set_PRIMASK(primask);
}