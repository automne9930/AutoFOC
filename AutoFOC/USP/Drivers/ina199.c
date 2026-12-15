// =========================================================================
//  @file    ina199.c
//  @brief   双 INA199A1 + ADC1/ADC2 注入同步相电流采样驱动实现
// =========================================================================

#include "ina199.h"

// ina199初始化函数
void ina199_init(ina199_t *dev, ADC_HandleTypeDef *hadc_u, ADC_HandleTypeDef *hadc_v)
{
    dev->hadc_u      = hadc_u;
    dev->hadc_v      = hadc_v;

    // amp_per_lsb表示“ADC的一个最小刻度等于多少安培(A,amper)”
    dev->amp_per_lsb = INA199_ADC_VREF / (INA199_ADC_MAX * INA199_R_SAMPLE * INA199_OP_GAIN);

    dev->offset_u    = 2047.5f;
    dev->offset_v    = 2047.5f;
    dev->calib_sum_u = 0U;
    dev->calib_sum_v = 0U;
    dev->calib_cnt   = 0U;
    dev->calibrated  = false;

    dev->raw_u       = 0U;
    dev->raw_v       = 0U;
    dev->i_u         = 0.0f;
    dev->i_v         = 0.0f;
    dev->i_w         = 0.0f;
}

/* 硬件自校准并启动双 ADC 注入同步采样（仅主 ADC1 开中断） */
void ina199_start(ina199_t *dev)
{
    // 启动ADC1/2
    HAL_ADCEx_Calibration_Start(dev->hadc_u);
    HAL_ADCEx_Calibration_Start(dev->hadc_v);

    // 开启ADC1的中断，因为ADC2和ADC1绑定，所以不必都开启
    HAL_ADCEx_InjectedStart_IT(dev->hadc_u);
    HAL_ADCEx_InjectedStart(dev->hadc_v);
}

// ina199业务函数：在回调函数 HAL_ADCEx_InjectedConvCpltCallback 中调用
void ina199_adc_cplt_handler(ina199_t *dev)
{
    // 读取ADC1/2的采样值（原始刻度值0~4095）
    uint16_t raw_u = (uint16_t)HAL_ADCEx_InjectedGetValue(dev->hadc_u, ADC_INJECTED_RANK_1);
    uint16_t raw_v = (uint16_t)HAL_ADCEx_InjectedGetValue(dev->hadc_v, ADC_INJECTED_RANK_1);

    // 写入结构体
    dev->raw_u = raw_u;
    dev->raw_v = raw_v;

    /* 阶段 1：开机零偏校准，累加前 N 次静止采样求平均 */
    if (!dev->calibrated)   // 如果校准标志位为false
    {
        dev->calib_sum_u += raw_u;
        dev->calib_sum_v += raw_v;
        dev->calib_cnt++;

        if (dev->calib_cnt >= INA199_CALIB_SAMPLES)
        {
            dev->offset_u   = (float)dev->calib_sum_u / (float)INA199_CALIB_SAMPLES;
            dev->offset_v   = (float)dev->calib_sum_v / (float)INA199_CALIB_SAMPLES;
            dev->calibrated = true;
        }
        return;
    }

    /* 阶段 2：正常换算三相电流 (A) */
    float i_u = ((float)raw_u - dev->offset_u) * dev->amp_per_lsb;
    float i_v = ((float)raw_v - dev->offset_v) * dev->amp_per_lsb;

    // 赋值给结构体
    dev->i_u = i_u;
    dev->i_v = i_v;
    dev->i_w = -(i_u + i_v);    // 三相电时刻有iu+iv+iw=0
}

// 读取ina199结构体的校准是否完成
bool ina199_is_calibrated(const ina199_t *dev)
{
    return dev->calibrated;
}

// 手动触发静态零偏校准（调用前请确保三相 PWM 占空比为 0）
void ina199_start_offset_calib(ina199_t *dev)
{
    dev->calib_sum_u = 0U;
    dev->calib_sum_v = 0U;
    dev->calib_cnt   = 0U;
    dev->calibrated  = false;   // 调整校准标志位0，从而触发校准程序
}