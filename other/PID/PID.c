#include "PID.h"

/**
  * 函    数：PID计算及结构体变量值更新
  * 参    数：PID_t * 指定结构体的地址
  * 返 回 值：无
  * 说    明：本函数沿用原标准库工程实现。
  *           位置式公式：Out = Kp*Error0 + Ki*ErrorInt + Kd*(Error0-Error1)
  *           积分仅在 Ki != 0 时累加，否则清零；微分按相邻两次误差差计算；
  *           输出只做上下限幅，未额外加入抗积分饱和，以保持原控制行为。
  */
void PID_Update(PID_t *p)
{
    /* 获取本次误差和上次误差 */
    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;

    /* 误差积分：Ki 为 0 时清零，避免调试/停机期间积分残留 */
    if (p->Ki != 0)
    {
        p->ErrorInt += p->Error0;
    }
    else
    {
        p->ErrorInt = 0;
    }

    /* 位置式 PID 计算 */
    p->Out = p->Kp * p->Error0
           + p->Ki * p->ErrorInt
           + p->Kd * (p->Error0 - p->Error1);

    /* 输出限幅 */
    if (p->Out > p->OutMax)
    {
        p->Out = p->OutMax;
    }
    if (p->Out < p->OutMin)
    {
        p->Out = p->OutMin;
    }
}

/**
  * 函    数：清空 PID 历史状态，并用当前实际值预置误差历史
  * 参    数：p      指定结构体的地址
  *            actual 当前实际值（角度 ADC 值或累计位置）
  * 返 回 值：无
  * 说    明：Target 保持不变，便于位置目标在停机期间通过 K2/K3 调整。
  *           Error0 = Error1 = Target - actual，使重启后的第一次更新
  *           微分项为 0；ErrorInt 与 Out 清零，避免积分残留和输出跳变。
  */
void PID_Reset(PID_t *p, float actual)
{
    p->Actual = actual;
    p->Error0 = p->Target - actual;
    p->Error1 = p->Error0;
    p->ErrorInt = 0.0f;
    p->Out = 0.0f;
}
