// =========================================================================
//  @file    foc.h
//  @brief   FOC 核心数据结构、坐标变换接口与主运行逻辑
//  @note    物理单位：角度 rad、电流 A、电压 V、周期 s
// =========================================================================
#ifndef __FOC_H
#define __FOC_H

#include "pid.h"
#include "svpwm.h"
#include <stdint.h>

/* 类型定义 ------------------------------------------------------------------*/
// FOC模式
typedef enum
{
    FOC_DISABLE = 0,       // 失能模式：三相输出 0
    FOC_MODE_VOLTAGE = 1,  // 电压开环：给定 target_uq (V)，验证零点/方向用
    FOC_MODE_CURRENT = 2,  // 电流闭环：给定 target_id / target_iq (A)
    FOC_MODE_TORQUE  = 3,  // 力矩闭环：给定 target_torque (N·m)，内部换算为 target_iq
    FOC_MODE_SPEED   = 4,  // 速度闭环：速度-电流双环串级，给定 target_speed (rad/s)
    FOC_MODE_POSITION = 5, // 位置闭环：位置-电流双环（MIT 阻抗式），给定 target_pos (rad)
} foc_mode_t;

// FOC静态参数
typedef struct
{
    float    zero_angle_rad;  /**< U 相零点机械角度 (rad) */
    uint8_t  pole_pairs;      /**< 极对数 */
    float    kt;              /**< 转矩常数 (N·m/A) */
    int8_t   sensor_dir;      /**< 编码器极性：+1 或 -1 */
    float    v_dc;            /**< 母线电压 (V) */
    float    dt;              /**< 控制周期 (s)，8 kHz = 1.0f / 8000.0f */
    uint16_t speed_prescaler; /**< 角度差分测速分频数（如 8 表示 8 kHz / 8 = 1 kHz 测速） */
    uint16_t outer_prescaler; /**< 外环（速度/位置）控制分频数（如 8 表示 1 kHz） */

    // 电流环PID参数（d/q 轴共用）
    float    i_kp, i_ki, i_kd;
    float    max_current;    /**< 最大允许相电流上限 (A)，受 INA199 ±1.65A 量程约束建议 ≤1.5A */

    // 速度环PID参数（输出目标 iq，单位 A）
    float    spd_kp, spd_ki, spd_kd;
    float    max_speed;      /**< 位置/速度环最大允许角速度上限 (rad/s) */

    // 位置环PID参数（直接输出目标 iq，单位 A）
    // 需要注意的是，位置环pid单独在foc逻辑中使用微分先行，以避免二次微分带来的问题，因此不要单独在debug中修改pid.pos.kd（虽然也写了保护措施）
    float    pos_kp, pos_ki, pos_kd;
} foc_config_t;

// FOC结构体
typedef struct
{
    foc_config_t     cfg;       /**< 电机与 PID 配置参数 */
    foc_mode_t       mode;      /**< 当前运行模式 */
    volatile uint8_t tick;      /**< 8 kHz 节拍标志位（由 ADC 中断置 1，主循环清 0） */

    /* 目标值 */
    float        target_uq;     /**< VOLTAGE 模式目标电压 (V) */
    float        target_id;     /**< CURRENT 模式目标 d 轴电流 (A) */
    float        target_iq;     /**< CURRENT 模式目标 q 轴电流 (A) */
    float        target_torque; /**< TORQUE 模式目标力矩 (N·m) */
    float        target_speed;  /**< SPEED 模式目标角速度 (rad/s) */
    float        target_pos;    /**< POSITION 模式目标多圈位置 (rad) */

    /* 三环 PID */
    pid_t        pid_id;
    pid_t        pid_iq;
    pid_t        pid_speed;
    pid_t        pid_pos;

    /* SVPWM */
    svpwm_t      svpwm;

    /* 传感器数据 */
    float        mech_angle;    /**< 当前单圈机械角度 (rad) */
    float        multi_angle;   /**< 当前多圈机械角度 (rad) */
    float        i_u, i_v;      /**< 当前 U/V 相电流 (A) */

    /* FOC差分测速 */
    float        last_mech_angle;
    uint16_t     speed_cnt;
    uint8_t      speed_inited;
    float        speed_rad;     /**< 机械角速度 (rad/s)，正方向与 +iq 一致 */
    float        speed_rpm;     /**< 电机转速 (RPM) */

    /* 外环分频计数 */
    uint16_t     outer_cnt;     /**< 外环（速度/位置）分频计数器 */

    /* FOC过程数据 */
    float        theta_e;       /**< 电角度 (rad) */
    float        pos_rad;       /**< 相对零点的多圈位置 (rad)，正方向与 +iq 一致 */
    float        torque;        /**< 实时估算电磁力矩 (N·m) = kt * i_q */
    float        i_alpha, i_beta;
    float        i_d, i_q;
    float        u_d, u_q;
    float        u_alpha, u_beta;
} foc_t;

/* 坐标变换接口 --------------------------------------------------------------*/
void  clarke(float i_u, float i_v, float *i_alpha, float *i_beta);
void  park(float i_alpha, float i_beta, float sin_e, float cos_e, float *i_d, float *i_q);
void  inv_park(float u_d, float u_q, float sin_e, float cos_e, float *u_alpha, float *u_beta);
float mech2elec(const foc_t *foc, float mech_angle_rad);

/* FOC 主业务接口 ------------------------------------------------------------*/
void  foc_init(foc_t *foc, const foc_config_t *cfg);
void  foc_set_mode(foc_t *foc, foc_mode_t mode);
void  foc_update(foc_t *foc, float mech_angle_rad, float multi_angle_rad, float i_u, float i_v);
void  foc_run(foc_t *foc);
void  foc_voltage_ring(foc_t *foc, float target_uq);                    // 电压环
void  foc_current_ring(foc_t *foc, float target_id, float target_iq);   // 电流环
void  foc_torque_ring(foc_t *foc, float target_torque);                 // 力矩环
void  foc_speed_ring(foc_t *foc, float target_speed);                   // 速度环
void  foc_position_ring(foc_t *foc, float target_pos);                  // 位置环

#endif /* __FOC_H */
