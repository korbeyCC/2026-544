/**
 * @file    mid_motor.h
 * @brief   通用多路电机档位映射、防带速换向与堵转解锁安全控制插件头文件
 * @details 零硬件耦合、零额外任务栈 (基于 FreeRTOS 10ms 软件定时器自闭环)：
 *          1. 档位线性映射：支持每路独立配置最小起转占空比下限 (避开 BLDC/DC 死区) 与最大档位；
 *          2. 硬件防呆换向死区：严禁旋转中直接翻转方向引脚；即使先 Stop 1ms 后立刻反向启动，
 *             也会根据已停机时长自动补足 0% 停稳死区后再切换方向；
 *          3. BLDC 堵转自锁解锁：提供 MID_Motor_RequestUnlock() 输出 0% 停机窗口复位内置保护；
 *          4. 连续运行计时：MID_Motor_GetRunMs() 天然供上层电流/FG 起步浪涌屏蔽期使用。
 */

#ifndef __MID_MOTOR_H
#define __MID_MOTOR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MID_MOTOR_MAX_CHANNELS
#define MID_MOTOR_MAX_CHANNELS          4u      /**< 最大支持电机通道数 (可编译期覆写) */
#endif

#define MID_MOTOR_DUTY_MAX_PERMILLE     1000u   /**< 满量程占空比千分比 (100.0%) */
#define MID_MOTOR_DEFAULT_DEADTIME_MS   300u    /**< 默认换向前 0% 停稳死区时长 (ms) */
#define MID_MOTOR_DEFAULT_UNLOCK_MS     300u    /**< 默认 BLDC 堵转自锁 PWM=0 解锁时长 (ms) */

/**
 * @brief 电机逻辑转向枚举
 */
typedef enum {
    MID_MOTOR_DIR_CW  = 0,      /**< 正转 */
    MID_MOTOR_DIR_CCW = 1       /**< 反转 */
} MID_Motor_Dir_t;

/**
 * @brief 单路电机调速与安全参数配置结构体
 */
typedef struct {
    uint16_t min_permille;      /**< 1 档最小有效起步占空比千分比 (如 300 表示 30%) */
    uint16_t max_permille;      /**< 满档占空比千分比 (默认 1000 表示 100%) */
    uint16_t max_level;         /**< 菜单最大档位数 (如 10 / 20 / 99) */
    uint16_t dir_deadtime_ms;   /**< 换向前强制 0% 停稳死区时长 (ms, 默认 300) */
    uint16_t unlock_hold_ms;    /**< 堵转解锁 0% 保持时长 (ms, 默认 300) */
} MID_Motor_Config_t;

/**
 * @brief 底层硬件驱动操作表 (由具体项目 BSP 注入，实现零引脚耦合)
 */
typedef struct {
    /** 设置指定通道 PWM 占空比 (0 ~ 1000‰, 0=停转) */
    void (*set_duty_permille)(uint8_t ch, uint16_t permille);
    /** 设置指定通道方向引脚 (仅在停稳死区后被本插件调用) */
    void (*set_dir)(uint8_t ch, MID_Motor_Dir_t dir);
    /** 可选：一键硬件紧急切断全部通道 PWM (传 NULL 时逐通道调用 set_duty_permille(ch, 0)) */
    void (*emergency_stop_all)(void);
} MID_Motor_HwOps_t;

/**
 * @brief  初始化多路电机安全控制插件 (绑定底层驱动并自闭环启动 10ms FreeRTOS 软件定时器)
 * @param  ch_count: 实际使用的电机路数 (1 ~ MID_MOTOR_MAX_CHANNELS)
 * @param  ops     : 底层 PWM/方向驱动回调表指针
 */
void MID_Motor_Init(uint8_t ch_count, const MID_Motor_HwOps_t *ops);

/**
 * @brief  配置指定电机通道的档位曲线与换向保护参数
 * @param  ch : 通道索引 (0 ~ ch_count-1)
 * @param  cfg: 参数配置指针
 */
void MID_Motor_ConfigChannel(uint8_t ch, const MID_Motor_Config_t *cfg);

/**
 * @brief  将菜单档位换算为占空比千分比 (0档=0, 1档=min_permille, max_level=max_permille)
 */
uint16_t MID_Motor_LevelToPermille(uint8_t ch, uint16_t level);

/**
 * @brief  按档位与目标方向驱动指定电机 (自动执行防带速换向保护)
 */
void MID_Motor_RunLevel(uint8_t ch, uint16_t level, MID_Motor_Dir_t dir);

/**
 * @brief  按千分比与目标方向直接驱动指定电机 (供点动/定速场景使用)
 */
void MID_Motor_RunPermille(uint8_t ch, uint16_t permille, MID_Motor_Dir_t dir);

/**
 * @brief  停止指定电机 (PWM 立即归 0 并开始累计停稳时间 stop_ms)
 */
void MID_Motor_Stop(uint8_t ch);

/**
 * @brief  触发指定电机 0% 停机解锁窗口 (用于复位 BLDC 堵转自锁)
 */
void MID_Motor_RequestUnlock(uint8_t ch);

/**
 * @brief  一键紧急切断全部电机 PWM 输出 (同步直调底层硬件归 0)
 */
void MID_Motor_AllOff(void);

/**
 * @brief  查询指定电机当前是否处于有效 PWM 驱动运转中 (非停机且非换向等待)
 */
bool MID_Motor_IsRunning(uint8_t ch);

/**
 * @brief  查询指定电机本次连续运转已持续的毫秒数 (停机或换向死区返回 0)
 */
uint32_t MID_Motor_GetRunMs(uint8_t ch);

/**
 * @brief  查询指定电机当前逻辑方向
 */
MID_Motor_Dir_t MID_Motor_GetDir(uint8_t ch);

#ifdef __cplusplus
}
#endif

#endif /* __MID_MOTOR_H */
