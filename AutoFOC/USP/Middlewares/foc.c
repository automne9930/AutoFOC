// =========================================================================
//  @file    foc.c
//  @brief   FOC 基础坐标变换与主运行逻辑实现
// =========================================================================
#include "foc.h"
#include <math.h>

/* 常量定义 ------------------------------------------------------------------*/
#define FOC_INV_SQRT3    0.57735026919f  // 1 / sqrt(3) 
#define FOC_PI           3.14159265359f
#define FOC_TWO_PI       6.28318530718f
#define FOC_RADS_TO_RPM    9.54929658551f  // rad/s → rpm的转换系数
#define FOC_I_LPF_ALPHA    0.8f            // d/q 电流一阶低通滤波系数 
#define FOC_SPD_LPF_ALPHA  0.1f            // 差分测速一阶低通滤波系数 【速度滤波要猛一些才行】

/* 内部函数 ------------------------------------------------------------------*/
// 一阶低通滤波器
static inline float lpf(float in, float last, float alpha)
{
    return alpha * in + (1.0f - alpha) * last;
}

// 裁切上下限幅
static inline float clip(float val, float min, float max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/* 坐标变换实现 --------------------------------------------------------------*/
// Clarke 变换：(i_u, i_v) -> (i_alpha, i_beta)
void clarke(float i_u, float i_v, float *i_alpha, float *i_beta)
{
    *i_alpha = i_u;
    *i_beta  = (i_u + 2.0f * i_v) * FOC_INV_SQRT3;
}

// Park 变换：(i_alpha, i_beta) -> (i_d, i_q)
void park(float i_alpha, float i_beta, float sin_e, float cos_e, float *i_d, float *i_q)
{
    *i_d =  i_alpha * cos_e + i_beta * sin_e;
    *i_q = -i_alpha * sin_e + i_beta * cos_e;
}

// 反 Park 变换：(u_d, u_q) -> (u_alpha, u_beta)
void inv_park(float u_d, float u_q, float sin_e, float cos_e, float *u_alpha, float *u_beta)
{
    *u_alpha = u_d * cos_e - u_q * sin_e;
    *u_beta  = u_d * sin_e + u_q * cos_e;
}

// 机械角度 -> 电角度
float mech2elec(const foc_t *foc, float mech_angle_rad)
{
    // 电角度 =（机械角度-机械零点）*极对数
    float elec_angle_rad = foc->cfg.sensor_dir * (mech_angle_rad - foc->cfg.zero_angle_rad) * (float)foc->cfg.pole_pairs; 
    return elec_angle_rad;
}

/* FOC 主业务实现 ------------------------------------------------------------*/
// 初始化 FOC
void foc_init(foc_t *foc, const foc_config_t *cfg)
{
    // 目标参数
    foc->cfg       = *cfg;
    foc->mode      = FOC_DISABLE;
    foc->tick      = 0;
    foc->target_uq     = 0.0f;
    foc->target_id     = 0.0f;
    foc->target_iq     = 0.0f;
    foc->target_torque = 0.0f;
    foc->target_speed  = 0.0f;
    foc->target_pos    = 0.0f;

    // 传感器参数
    foc->mech_angle    = 0.0f;
    foc->multi_angle   = 0.0f;
    foc->i_u           = 0.0f;
    foc->i_v           = 0.0f;

    // 过程变量
    foc->theta_e       = 0.0f;
    foc->pos_rad       = 0.0f;
    foc->torque        = 0.0f;
    foc->i_alpha       = 0.0f;
    foc->i_beta        = 0.0f;
    foc->i_d           = 0.0f;
    foc->i_q           = 0.0f;
    foc->u_d           = 0.0f;
    foc->u_q           = 0.0f;
    foc->u_alpha       = 0.0f;
    foc->u_beta        = 0.0f;

    // FOC速度差分
    foc->speed_rad       = 0.0f;
    foc->speed_rpm       = 0.0f;
    foc->last_mech_angle = 0.0f;
    foc->speed_cnt       = 0;
    foc->speed_inited    = 0;

    // 外环分频
    foc->outer_cnt       = 0;

    // SVPWM相关
    foc->svpwm.v_dc   = cfg->v_dc;
    foc->svpwm.d_u    = 0.0f;
    foc->svpwm.d_v    = 0.0f;
    foc->svpwm.d_w    = 0.0f;
    foc->svpwm.sector = 0;

    // 电流环 PID 限幅为内切圆最大相电压 v_dc / sqrt(3)（d/q 轴共用同一套增益）
    float u_max = cfg->v_dc * FOC_INV_SQRT3;
    pid_init(&foc->pid_id, cfg->i_kp, cfg->i_ki, cfg->i_kd, -u_max, u_max);
    pid_init(&foc->pid_iq, cfg->i_kp, cfg->i_ki, cfg->i_kd, -u_max, u_max);

    // 速度环与位置环均直接输出目标 iq（限幅 ±max_current）
    // 位置环微分项采用外部速度微分先行 (-pos_kd * speed_rad) 为了避免重复， pid_pos 内部 kd 置 0
    pid_init(&foc->pid_speed, cfg->spd_kp, cfg->spd_ki, cfg->spd_kd, -cfg->max_current, cfg->max_current);
    pid_init(&foc->pid_pos,   cfg->pos_kp, cfg->pos_ki, 0.0f,        -cfg->max_current, cfg->max_current);
}

// 切换 FOC 模式（清空三环 PID 历史积分，防止切换瞬间突跳）
void foc_set_mode(foc_t *foc, foc_mode_t mode)
{
    if (foc->mode != mode)
    {
        pid_reset(&foc->pid_id);
        pid_reset(&foc->pid_iq);
        pid_reset(&foc->pid_speed);
        pid_reset(&foc->pid_pos);
        foc->outer_cnt = 0;
        foc->mode = mode;
    }
}

// 更新传感器输入数据（单圈/多圈机械角度与 U/V 相电流），并按分频周期执行角度差分测速
void foc_update(foc_t *foc, float mech_angle_rad, float multi_angle_rad, float i_u, float i_v)
{
    // 更新传感器数据
    foc->mech_angle  = mech_angle_rad;
    foc->multi_angle = multi_angle_rad;
    foc->pos_rad     = (float)foc->cfg.sensor_dir * (multi_angle_rad - foc->cfg.zero_angle_rad);
    foc->i_u         = i_u;
    foc->i_v         = i_v;

    // 通过角度差分测量电机角速度
    if (!foc->speed_inited)     // 首次上电只记录初始角度，避免产生首帧速度尖峰
    {
        foc->last_mech_angle = mech_angle_rad;
        foc->speed_cnt       = 0;
        foc->speed_inited    = 1;
        return;
    }
    // 默认分频数为 1
    uint16_t psc = (foc->cfg.speed_prescaler > 0) ? foc->cfg.speed_prescaler : 1;

    // 传感器分频测速（如 8 kHz / 8 = 1 kHz）
    foc->speed_cnt++;
    if (foc->speed_cnt >= psc)
    {
        foc->speed_cnt = 0;

        // 角度差分并处理 0 / 2π 跨零点跳变
        float diff = mech_angle_rad - foc->last_mech_angle;
        if (diff > FOC_PI)       diff -= FOC_TWO_PI;
        else if (diff < -FOC_PI) diff += FOC_TWO_PI;
        foc->last_mech_angle = mech_angle_rad;

        // 换算角速度 (rad/s) 与 RPM，并乘以 sensor_dir 保持正方向与 +iq 一致
        float dt_spd   = foc->cfg.dt * (float)psc;
        float raw_spd  = (float)foc->cfg.sensor_dir * diff / dt_spd;
        foc->speed_rad = lpf(raw_spd, foc->speed_rad, FOC_SPD_LPF_ALPHA);
        foc->speed_rpm = foc->speed_rad * FOC_RADS_TO_RPM;
    }
}

// FOC 主运行函数：使用结构体中已更新的机械角度与 U/V 相电流，解算三相占空比存入 foc->svpwm
void foc_run(foc_t *foc)
{
    // 1. 计算实时电角度，并共用一次 sin/cos
    float theta_e = mech2elec(foc, foc->mech_angle);
    float sin_e   = sinf(theta_e);
    float cos_e   = cosf(theta_e);
    foc->theta_e  = theta_e;

    // 2. Clarke + Park变换（读取实际值iu/iv → id/iq）
    float id_raw, iq_raw;
    clarke(foc->i_u, foc->i_v, &foc->i_alpha, &foc->i_beta);
    park(foc->i_alpha, foc->i_beta, sin_e, cos_e, &id_raw, &iq_raw);

    // 【对电流进行LPF一阶低通滤波】
    foc->i_d    = lpf(id_raw, foc->i_d, FOC_I_LPF_ALPHA);
    foc->i_q    = lpf(iq_raw, foc->i_q, FOC_I_LPF_ALPHA);
    foc->torque = foc->cfg.kt * foc->i_q;       // 估算当前力矩(N·m)

    // 3. 按当前模式计算旋转坐标系电压 (u_d, u_q)
    switch (foc->mode)
    {
        // [1]电压开环模式：直接输入foc中存储的目标uq
        case FOC_MODE_VOLTAGE:
            foc->u_d = 0.0f;
            foc->u_q = foc->target_uq;
            break;

        // [2]闭环模式（电流 / 力矩 / 速度 / 位置）：内环统一执行 8 kHz d/q 电流闭环
        case FOC_MODE_CURRENT:
        case FOC_MODE_TORQUE:
        case FOC_MODE_SPEED:
        case FOC_MODE_POSITION:
            foc->u_d = pid_calc(&foc->pid_id, foc->target_id, foc->i_d, foc->cfg.dt);
            foc->u_q = pid_calc(&foc->pid_iq, foc->target_iq, foc->i_q, foc->cfg.dt);
            break;

        // [3]FOC失能模式：无输出
        case FOC_DISABLE:
        default:
            foc->u_d = 0.0f;
            foc->u_q = 0.0f;
            foc->svpwm.d_u = 0.0f;
            foc->svpwm.d_v = 0.0f;
            foc->svpwm.d_w = 0.0f;
            return;
    }

    // 4. 反 Park（输出ud/uq → uα/uβ）
    inv_park(foc->u_d, foc->u_q, sin_e, cos_e, &foc->u_alpha, &foc->u_beta);

    // 5. SVPWM输出三相占空比
    svpwm_calc(foc->u_alpha, foc->u_beta, foc->cfg.v_dc, &foc->svpwm);
}

// FOC电压环（单位：V），仅在 FOC_MODE_VOLTAGE 模式下运行
void foc_voltage_ring(foc_t *foc, float target_uq)
{
    if (foc->mode != FOC_MODE_VOLTAGE) return;      // 非电压模式下不运行该函数

    float u_max    = foc->cfg.v_dc * FOC_INV_SQRT3; // 计算上下限电压Umax
    foc->target_uq = clip(target_uq, -u_max, u_max);
    foc_run(foc);
}

// FOC电流环（单位：A），仅在 FOC_MODE_CURRENT 模式下运行
void foc_current_ring(foc_t *foc, float target_id, float target_iq)
{
    if (foc->mode != FOC_MODE_CURRENT) return;      // 非电流模式下不运行该函数
    foc->target_id = clip(target_id, -foc->cfg.max_current, foc->cfg.max_current);
    foc->target_iq = clip(target_iq, -foc->cfg.max_current, foc->cfg.max_current);
    foc_run(foc);
}

// FOC力矩环（单位：N·m），仅在 FOC_MODE_TORQUE 模式下运行
void foc_torque_ring(foc_t *foc, float target_torque)
{
    if (foc->mode != FOC_MODE_TORQUE) return;       // 非力矩模式下不运行该函数
    foc->target_torque = target_torque;

    float iq_ref       = target_torque / foc->cfg.kt;   // 利用力矩常数转换为所需要的电流
    foc->target_id     = 0.0f;
    foc->target_iq     = clip(iq_ref, -foc->cfg.max_current, foc->cfg.max_current);
    foc_run(foc);
}

// FOC速度环（单位：rad/s），仅在 FOC_MODE_SPEED 模式下运行
// 按 outer_prescaler 独立分频计算速度 PID 输出目标 iq -> 送入内环电流闭环
void foc_speed_ring(foc_t *foc, float target_speed)
{
    if (foc->mode != FOC_MODE_SPEED) return;        // 非速度模式下不运行该函数
    foc->target_speed = clip(target_speed, -foc->cfg.max_speed, foc->cfg.max_speed);

    uint16_t psc = (foc->cfg.outer_prescaler > 0) ? foc->cfg.outer_prescaler : 1;
    foc->outer_cnt++;
    if (foc->outer_cnt >= psc)
    {
        foc->outer_cnt = 0;
        float dt_outer = foc->cfg.dt * (float)psc;
        foc->target_id = 0.0f;
        foc->target_iq = pid_calc(&foc->pid_speed, foc->target_speed, foc->speed_rad, dt_outer);
    }
    foc_run(foc);
}

// FOC位置环（单位：rad，相对零点的多圈角度），仅在 FOC_MODE_POSITION 模式下运行
// 位置-电流双环（微分先行）：iq = P + I - pos_kd * speed_rad，直接送入电流内环
void foc_position_ring(foc_t *foc, float target_pos)
{
    if (foc->mode != FOC_MODE_POSITION) return;     // 非位置模式下不运行该函数
    foc->target_pos = target_pos;

    // 保护措施（若直接在debug端修改pid_pos.kd）
    if (foc->pid_pos.kd != 0)
    {
        foc->cfg.pos_kd = foc->pid_pos.kd;
        foc->pid_pos.kd = 0.0f;
    }

    uint16_t psc = (foc->cfg.outer_prescaler > 0) ? foc->cfg.outer_prescaler : 1;
    foc->outer_cnt++;
    if (foc->outer_cnt >= psc)
    {
        foc->outer_cnt = 0;
        float dt_outer = foc->cfg.dt * (float)psc;
        float iq_pi    = pid_calc(&foc->pid_pos, foc->target_pos, foc->pos_rad, dt_outer);
        float iq_ref   = iq_pi - foc->cfg.pos_kd * foc->speed_rad;
        foc->target_id = 0.0f;
        foc->target_iq = clip(iq_ref, -foc->cfg.max_current, foc->cfg.max_current);
    }
    foc_run(foc);
}


