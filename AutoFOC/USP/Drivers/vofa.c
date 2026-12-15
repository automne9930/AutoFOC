// =========================================================================
//  @file    vofa.c
//  @brief   VOFA+ JustFloat 协议串口 DMA 发送驱动库实现
// =========================================================================
#include "vofa.h"
#include <string.h>

// 初始化 VOFA+
void vofa_init(vofa_t *dev, UART_HandleTypeDef *huart, uint8_t ch_num, uint32_t period_ms)
{
    if (ch_num == 0)           ch_num = 1;
    if (ch_num > VOFA_MAX_CH)  ch_num = VOFA_MAX_CH;

    dev->huart     = huart;
    dev->ch_num    = ch_num;
    dev->period_ms = period_ms;
    dev->last_tick = 0;

    memset(dev->tx_buf, 0, sizeof(dev->tx_buf));

    // 在 N 个 float 之后写入 JustFloat 固定帧尾：0x00, 0x00, 0x80, 0x7F (+Inf)
    uint16_t tail_pos = (uint16_t)ch_num * 4;
    dev->tx_buf[tail_pos + 0] = 0x00;
    dev->tx_buf[tail_pos + 1] = 0x00;
    dev->tx_buf[tail_pos + 2] = 0x80;
    dev->tx_buf[tail_pos + 3] = 0x7F;
}

//  设置第 idx (0 ~ ch_num-1) 通道的浮点数值 
void vofa_set_ch(vofa_t *dev, uint8_t idx, float val)
{
    if (idx >= dev->ch_num)
    {
        return;
    }
    memcpy(&dev->tx_buf[(uint16_t)idx * 4], &val, sizeof(float));
}

// 立即发起一次非阻塞 DMA 发送 
HAL_StatusTypeDef vofa_send_dma(vofa_t *dev)
{
    if (dev->huart == NULL || dev->huart->gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }
    uint16_t frame_len = (uint16_t)dev->ch_num * 4 + 4;
    return HAL_UART_Transmit_DMA(dev->huart, dev->tx_buf, frame_len);
}

// 按 period_ms 周期自动非阻塞发送
void vofa_task(vofa_t *dev)
{
    uint32_t now = HAL_GetTick();       // 获取时间戳（ms）
    if ((now - dev->last_tick) < dev->period_ms)  return;   // 若时间未超过period则返回
    if (vofa_send_dma(dev) == HAL_OK) dev->last_tick = now; // 反之发送，并在发送成功后记录该时刻时间
}
