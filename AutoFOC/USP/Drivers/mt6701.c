// =========================================================================
//  @file    mt6701.c
//  @brief   MT6701 14-bit 磁编码器 SPI + DMA 驱动实现
//  @author  Automne
//  @date    2026-12-14
//  
//  @note    硬件约定：
//           - SPI Mode 1 (CPOL = Low, CPHA = 2Edge)
//           - MSB First, 8-bit
//           - 软件CS线 (推挽输出), DMA Normal 模式连续 3 字节收发
//           - 24-bit 帧格式：D[13:0] | Mg[3:0] | CRC[5:0] (多项式 X^6 + X + 1)
// =========================================================================
#include "mt6701.h"

/* 私有函数 ------------------------------------------------------------------*/

/**
 * @brief  计算 MT6701 的 6 位 CRC 校验码 (多项式 X^6 + X + 1, 0x43)
 * @param  data18  高 18 位有效数据 (D[13:0] | Mg[3:0])
 * @retval 6 位 CRC 校验值
 */
static uint8_t mt6701_calc_crc6(uint32_t data18)
{
    uint8_t crc = 0;
    for (int i = 17; i >= 0; i--)
    {
        uint8_t bit = (uint8_t)((data18 >> i) & 0x01U);
        crc <<= 1;
        if (((crc >> 6) ^ bit) & 0x01U)
        {
            crc ^= 0x43U;
        }
        crc &= 0x3FU;
    }
    return crc;
}

static inline void mt6701_cs_low(const mt6701_t *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void mt6701_cs_high(const mt6701_t *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

/* 公共接口 ------------------------------------------------------------------*/

// mt6701初始化函数
void mt6701_init(mt6701_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    dev->hspi           = hspi;
    dev->cs_port        = cs_port;
    dev->cs_pin         = cs_pin;
    dev->tx_buf[0]      = 0x00U;
    dev->tx_buf[1]      = 0x00U;
    dev->tx_buf[2]      = 0x00U;
    dev->raw_angle      = 0U;
    dev->mag_status     = 0U;
    dev->angle_rad      = 0.0f;
    dev->full_rotations = 0;
    dev->multi_turn_rad = 0.0f;
    dev->crc_err_count  = 0U;
    dev->last_angle_rad = 0.0f;
    dev->initialized    = false;

    mt6701_cs_high(dev);
}

// mt6701启动函数
HAL_StatusTypeDef mt6701_start_dma(mt6701_t *dev)
{
    mt6701_cs_low(dev); // 拉低CS电平，开始接收数据
    return HAL_SPI_TransmitReceive_DMA(dev->hspi, dev->tx_buf, dev->rx_buf, 3U);    // DMA接受3字节之后触发中断
}

// mt6701核心业务函数（放在DMA中断中）
void mt6701_dma_cplt_handler(mt6701_t *dev)
{
    mt6701_cs_high(dev);    // 触发中断后拉高CS电平

    // 存放拼接的24bit数据帧
    uint32_t frame    = ((uint32_t)dev->rx_buf[0] << 16) |
                        ((uint32_t)dev->rx_buf[1] << 8)  |
                        ((uint32_t)dev->rx_buf[2]);
    // 存放crc校验位
    uint8_t  crc_recv = (uint8_t)(frame & 0x3FU);
    // 18bit数据帧
    uint32_t data18   = frame >> 6;

    // 如果crc校验通过，则存放数据
    if (mt6701_calc_crc6(data18) == crc_recv)
    {
        uint16_t raw  = (uint16_t)((frame >> 10) & 0x3FFFU);
        float    rad  = (float)raw * (MT6701_TWO_PI / MT6701_CPR);

        dev->raw_angle  = raw;
        dev->mag_status = (uint8_t)((frame >> 6) & 0x0FU);
        dev->angle_rad  = rad;

        if (!dev->initialized)
        {
            dev->last_angle_rad = rad;
            dev->initialized    = true;
        }
        else
        {
            float diff = rad - dev->last_angle_rad;
            if (diff > MT6701_PI)
            {
                dev->full_rotations--;
            }
            else if (diff < -MT6701_PI)
            {
                dev->full_rotations++;
            }
            dev->last_angle_rad = rad;
        }

        dev->multi_turn_rad = (float)dev->full_rotations * MT6701_TWO_PI + rad;
    }
    else
    {
        dev->crc_err_count++;
    }

    mt6701_start_dma(dev);
}

// 放在 HAL_SPI_ErrorCallback() 中断回调里执行，当DMA卡死时可以自动拉高CS再恢复
void mt6701_dma_error_handler(mt6701_t *dev)
{
    mt6701_cs_high(dev);
    mt6701_start_dma(dev);
}

float mt6701_get_angle_rad(const mt6701_t *dev)
{
    return dev->angle_rad;
}

float mt6701_get_multi_turn_rad(const mt6701_t *dev)
{
    return dev->multi_turn_rad;
}