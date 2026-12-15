// =========================================================================
//  @file    Service_Communication.cpp
//  @brief   FOC业务中所用到的通讯配置
//  @author  Automne
//  @date    2026-12-14
//  
//  @note    通讯相关的回调函数
// =========================================================================
#include "internal.h"

// SPI配置（mt6701）----------------------------------------------------------

/* SPI DMA 收发完成回调（由 DMA1_Channel2/3 中断触发） */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == mt6701.hspi) mt6701_dma_cplt_handler(&mt6701);
}

/* SPI 错误回调（自动拉高拉低 CS 并重启 DMA，防止卡死） */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == mt6701.hspi) mt6701_dma_error_handler(&mt6701);
}

// ADC配置（INA199）----------------------------------------------------------
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == ina199.hadc_u)
    {
        ina199_adc_cplt_handler(&ina199);
        if (ina199_is_calibrated(&ina199))
        {
            foc.tick = 1;   // ADC触发的频率为8KHz，令此频率为FOC运行频率
        }
    }
}