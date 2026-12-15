// =========================================================================
//  @file    svpwm.c
//  @brief   svpwm(空间矢量调制)的算法实现
//  @note    
// =========================================================================
#include "svpwm.h"
#include <math.h>
#include <stdbool.h>

/* 常量定义 ------------------------------------------------------------------*/
#define SVPWM_SQRT3    1.73205080757f
#define SVPWM_SQRT3_2  0.86602540378f  /* sqrt(3) / 2 */

/* 6 个基础矢量开关状态：0°, 60°, 120°, 180°, 240°, 300° */
static const uint8_t svpwm_vec[6][3] = 
{
    {1, 0, 0}, 
    {1, 1, 0}, 
    {0, 1, 0},
    {0, 1, 1}, 
    {0, 0, 1}, 
    {1, 0, 1}
};

// 根据1~6扇区对应的sin/cos值（查表）
static const float sin_tab[7] = {
    0.0f,  
    SVPWM_SQRT3_2,  
    SVPWM_SQRT3_2,  
    0.0f, 
   -SVPWM_SQRT3_2, 
   -SVPWM_SQRT3_2, 
    0.0f
};
static const float cos_tab[7] = {
    1.0f,  
    0.5f,          
   -0.5f,         
   -1.0f, 
   -0.5f,           
    0.5f,        
    1.0f
};

// K = 4*A + 2*B + C -> 扇区 1~6 
// 通过A、B、C三个判断条件计算的K = 4*A + 2*B + C就是目标电压的扇区
// 而该变量则略去了计算，直接对应K-ABC的查表结果
static const uint8_t k_to_sector[8] = {4, 6, 5, 5, 3, 1, 2, 2};

/* 函数实现 ------------------------------------------------------------------*/

// SVPWM计算函数（输入uα、uβ（单位:V）、以及母线电压vdc，并输出U、V、W三相占空比）
void svpwm_calc(float u_alpha, float u_beta, float v_dc, svpwm_t *out)
{
    out->v_dc = v_dc;

    /* 防止母线电压异常导致除零产生 NaN */
    if (v_dc < 1.0f)    // 母线电压小于0则说明参数错误
    {
        out->d_u = 0.0f;
        out->d_v = 0.0f;
        out->d_w = 0.0f;
        out->sector = 0U;
        return;
    }

    /* 1. 电压 (V) 按内切圆半径 (v_dc / sqrt(3)) 归一化 */
    float scale   = SVPWM_SQRT3 / v_dc;
    float u_a_n   = u_alpha * scale;
    float u_b_n   = u_beta  * scale;

    /* 2. 判断所在扇区 (1~6) */
    bool A = (u_b_n > 0.0f);
    bool B = (fabsf(u_b_n) > SVPWM_SQRT3 * fabsf(u_a_n));
    bool C = (u_a_n > 0.0f);
    uint8_t sector = k_to_sector[(A << 2) | (B << 1) | C];  // 判断电压对应扇区

    /* 3. 计算相邻两有效矢量作用时间 t1, t2 */
    float t1 = sin_tab[sector] * u_a_n - cos_tab[sector] * u_b_n;
    float t2 = cos_tab[sector - 1] * u_b_n - sin_tab[sector - 1] * u_a_n;

    /* 4. 过调制保护 + 计算零矢量时间 t0 */
    float t_sum = t1 + t2;
    if (t_sum > 1.0f)   // 如果t1、t2占空比加起来超过100%，则等比例缩放回100%
    {
        float inv_sum = 1.0f / t_sum;
        t1 *= inv_sum;
        t2 *= inv_sum;
    }
    float t0 = 1.0f - t1 - t2;

    /* 5. 七段式合成三相占空比 */
    uint8_t idx1 = sector - 1;  // 扇区起始边的下标
    uint8_t idx2 = sector % 6;  // 扇区结束边的下标

    // 计算u、v、w三相占空比
    out->d_u    = t1 * svpwm_vec[idx1][0] + t2 * svpwm_vec[idx2][0] + t0 * 0.5f;
    out->d_v    = t1 * svpwm_vec[idx1][1] + t2 * svpwm_vec[idx2][1] + t0 * 0.5f;
    out->d_w    = t1 * svpwm_vec[idx1][2] + t2 * svpwm_vec[idx2][2] + t0 * 0.5f;
    out->sector = sector;
}