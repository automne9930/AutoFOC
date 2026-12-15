// =========================================================================
//  @file    ina199.h
//  @brief   双 INA199A1 + ADC1/ADC2 注入同步相电流采样驱动
//  @note    硬件约定：
//           - PA0 (ADC1_IN0) 采 U 相，PA1 (ADC2_IN1) 采 V 相
//           - Dual Injected Simultaneous 模式，由 TIM1_TRGO 硬件触发
//           - R_SHUNT = 20 mΩ, INA199A1 增益 = 50, 中点偏置 = 1.65 V
// =========================================================================

#ifndef __INA199_H
#define __INA199_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* 硬件电路参数 --------------------------------------------------------------*/
#define INA199_ADC_VREF        3.3f     /**< ADC 参考电压 (V) */
#define INA199_ADC_MAX         4095.0f  /**< 12-bit ADC 满量程 */
#define INA199_R_SAMPLE         0.02f    /**< 采样电阻 (Ω) */
#define INA199_OP_GAIN         50.0f    /**< INA199A1 放大倍数 */
#define INA199_CALIB_SAMPLES   200U     /**< 静态零偏校准采样次数 */

/* 类型定义 ------------------------------------------------------------------*/
typedef struct
{
    /* 硬件句柄 */
    ADC_HandleTypeDef *hadc_u;
    ADC_HandleTypeDef *hadc_v;

    /* 换算系数（初始化时预计算，避免中断里做浮点除法） */
    float              amp_per_lsb;

    /* 静态零偏校准 */
    volatile float     offset_u;        /**< U 相零电流 ADC 基准值 (约为2048) */
    volatile float     offset_v;        /**< V 相零电流 ADC 基准值 (约为2048) */
    uint32_t           calib_sum_u;
    uint32_t           calib_sum_v;
    uint16_t           calib_cnt;
    volatile bool      calibrated;      /**< 零偏校准是否完成 */

    /* 实时采样数据（ISR 写入，外部只读） */
    volatile uint16_t  raw_u;           /**< ADC1 原始值 [0, 4095] */
    volatile uint16_t  raw_v;           /**< ADC2 原始值 [0, 4095] */
    volatile float     i_u;             /**< U 相电流 (A) */
    volatile float     i_v;             /**< V 相电流 (A) */
    volatile float     i_w;             /**< W 相电流 (A), 由 -(i_u + i_v) 推算 */
} ina199_t;

/* 公共接口 ------------------------------------------------------------------*/
void ina199_init(ina199_t *dev, ADC_HandleTypeDef *hadc_u, ADC_HandleTypeDef *hadc_v);
void ina199_start(ina199_t *dev);
void ina199_start_offset_calib(ina199_t *dev);
void ina199_adc_cplt_handler(ina199_t *dev);
bool ina199_is_calibrated(const ina199_t *dev);

#endif /* __INA199_H */