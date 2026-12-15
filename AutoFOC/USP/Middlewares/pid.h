// =========================================================================
//  @file    pid.h
//  @brief   通用型 PID 控制器
//  @author  Automne
//  @date    2026-12-15
//  
//  @note    本pid包含以下功能
//           - 1、支持通过pid_t创建多个控制器结构体
//           - 2、含有【输出限幅】【积分饱和（饱和限幅与输出限幅一致）】
// =========================================================================
#ifndef __PID_H
#define __PID_H

/* 类型定义 ------------------------------------------------------------------*/
typedef struct
{
    /* PID 增益参数 */
    float kp;
    float ki;
    float kd;

    /* 输出限幅 */
    float out_min;
    float out_max;

    /* 内部状态（便于Debug使用） */
    float current;
    float target;
    float integral;
    float error;
    float last_error;
    float out;
} pid_t;

/* 接口声明 ------------------------------------------------------------------*/
void  pid_init(pid_t *pid, float kp, float ki, float kd, float out_min, float out_max);
void  pid_set_gains(pid_t *pid, float kp, float ki, float kd);
void  pid_reset(pid_t *pid);
float pid_calc(pid_t *pid, float target, float current, float dt);

#endif /* __PID_H */
