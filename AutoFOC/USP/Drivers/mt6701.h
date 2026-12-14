// =========================================================================
//  @file    mt6701.h
//  @brief   MT6701 14-bit 磁编码器 SPI + DMA 驱动
//  @author  Automne
//  @date    2026-12-14
//  
//  @note    硬件约定：
//           - SPI Mode 1 (CPOL = Low, CPHA = 2Edge)
//           - MSB First, 8-bit
//           - 软件CS线 (推挽输出), DMA Normal 模式连续 3 字节收发
//           - 24-bit 帧格式：D[13:0] | Mg[3:0] | CRC[5:0] (多项式 X^6 + X + 1)
// =========================================================================

#ifndef __MT6701_H
#define __MT6701_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* 常量定义 ------------------------------------------------------------------*/
#define MT6701_CPR        16384.0f            /**< 14-bit 分辨率 (2^14) */
#define MT6701_TWO_PI     6.283185307179586f  /**< 2π */
#define MT6701_PI         3.141592653589793f  /**< π */

/* 类型定义 ------------------------------------------------------------------*/
typedef struct
{
    /* 硬件句柄 */
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;

    /* DMA 收发缓冲 */
    uint8_t            tx_buf[3];
    uint8_t            rx_buf[3];

    /* 实时测量数据（ISR 写入，外部只读） */
    volatile uint16_t  raw_angle;       /**< 原始角度 [0, 16383] */
    volatile uint8_t   mag_status;      /**< 磁场状态 Mg[3:0] (0=正常, 1=过强, 2=过弱) */
    volatile float     angle_rad;       /**< 单圈机械角度 [0, 2π) */
    volatile int32_t   full_rotations;  /**< 累计整圈数 */
    volatile float     multi_turn_rad;  /**< 连续多圈机械角度 (rad) */
    volatile uint32_t  crc_err_count;   /**< CRC 校验失败次数 */

    /* 内部状态 */
    float              last_angle_rad;
    bool               initialized;
} mt6701_t;

/* 接口声明 ------------------------------------------------------------------*/

void              mt6701_init(mt6701_t *dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);
HAL_StatusTypeDef mt6701_start_dma(mt6701_t *dev);
void              mt6701_dma_cplt_handler(mt6701_t *dev);
void              mt6701_dma_error_handler(mt6701_t *dev);

float             mt6701_get_angle_rad(const mt6701_t *dev);
float             mt6701_get_multi_turn_rad(const mt6701_t *dev);

#endif /* __MT6701_H */