#ifndef __PID_H
#define __PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* 位置式 PID 结构体。字段、顺序及计算语义与原标准库工程保持一致。 */
typedef struct
{
    float Target;
    float Actual;
    float Out;

    float Kp;
    float Ki;
    float Kd;

    float Error0;
    float Error1;
    float ErrorInt;

    float OutMax;
    float OutMin;
} PID_t;

/* 原始 PID 计算函数：误差积分与微分计算方式未作改动。 */
void PID_Update(PID_t *p);

/*
 * 安全扩展接口（原工程没有）：
 * 在启动、停止和安全停机时清空积分并同步历史误差，避免重新启动时
 * 由于旧 Error1/ErrorInt 产生微分冲击或积分残留。
 * 只初始化状态，不改变 PID_Update 的公式。
 */
void PID_Reset(PID_t *p, float actual);

#ifdef __cplusplus
}
#endif

#endif
