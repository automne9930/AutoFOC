// =========================================================================
//  @file    vofa.h
//  @brief   VOFA+ JustFloat 协议串口 DMA 发送驱动库
//  @author  Gemini Neon
//  @date    2026-12-15
//
//  @note    JustFloat 帧格式：N 个小端 IEEE-754 float + 帧尾 {0x00,0x00,0x80,0x7F}
//           支持 1 ~ VOFA_MAX_CH 通道，采用非阻塞 DMA 发送
// =========================================================================
#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"
#include <stdint.h>

/* 常量定义 ------------------------------------------------------------------*/
#define VOFA_MAX_CH  8   /**< 最大支持通道数（可按需扩大） */

/* 类型定义 ------------------------------------------------------------------*/
typedef struct
{
    UART_HandleTypeDef *huart;                      /**< 绑定的串口句柄 */
    uint8_t             ch_num;                     /**< 实际使用的通道数 (1~VOFA_MAX_CH) */
    uint32_t            period_ms;                  /**< 周期发送间隔 (ms) */
    uint32_t            last_tick;                  /**< 上次发送时间戳 (ms) */
    uint8_t             tx_buf[VOFA_MAX_CH * 4 + 4];/**< DMA 发送缓冲：N*float + 4B 帧尾 */
} vofa_t;

/* 公共接口 ------------------------------------------------------------------*/
void              vofa_init(vofa_t *dev, UART_HandleTypeDef *huart, uint8_t ch_num, uint32_t period_ms);
void              vofa_set_ch(vofa_t *dev, uint8_t idx, float val);
HAL_StatusTypeDef vofa_send_dma(vofa_t *dev);
void              vofa_task(vofa_t *dev);

#endif /* __VOFA_H */
