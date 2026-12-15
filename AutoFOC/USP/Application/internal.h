// =========================================================================
//  @file    internal.h
//  @brief   Application（业务层）的统筹
//  @author  Automne
//  @date    2026-12-14
//  
//  @note    -- Service_Communication.c：通讯配置
//           -- Service_Datapool.c：数据池
// =========================================================================
#ifndef __INTERNAL_H
#define __INTERNAL_H

// include------------------------------------------------------------------
#include "mt6701.h"
#include "drv8313.h"
#include "ina199.h"
#include "vofa.h"
#include "foc.h"

// Service_Communication.c：通讯配置------------------------------------------


// Service_Datapool.c：数据池------------------------------------------------
extern mt6701_t           mt6701;        // 磁编码器
extern drv8313_t          drv8313;       // UVW三相电流占空比输出
extern ina199_t           ina199;        // 三相电流采样
extern foc_t              foc;           // FOC 运行时结构体
extern const foc_config_t foc_cfg;       // FOC 静态配置参数
extern vofa_t             vofa;          // VOFA+ JustFloat 调试器
extern float              debug_target;  // 调试用变量

#endif /* __INTERNAL_H */
