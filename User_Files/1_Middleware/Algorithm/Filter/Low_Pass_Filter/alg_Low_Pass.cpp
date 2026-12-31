/**
 * @file alg_Low_Pass.cpp
 * @author oyyp
 * @brief 一阶低通滤波
 * @version 0.1
 * @date 2026-12-31 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "alg_Low_Pass.h"
#include "1_Middleware/Algorithm/Basic/alg_basic.h"

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化一阶低通滤波器，默认从零开始跟随
 *
 * @param sample_frequency 实际调用频率，单位 Hz
 * @param cutoff_frequency 截止频率，单位 Hz，越低则输出越平滑
 */
void Class_Low_Pass::Init(const float &sample_frequency, const float &cutoff_frequency)
{
    Reset(0.0f);
    Low_Pass_Parameter = 0.0f;

    // 频率无效时保持输出不变
    if (sample_frequency > 0.0f && cutoff_frequency > 0.0f)
    {
        const float angular_frequency = 2*PI* cutoff_frequency;
        Low_Pass_Parameter = -std::expm1(-angular_frequency / sample_frequency);
    }
}

/**
 * @brief 重置滤波状态，电机使能时可传入当前实测值
 *
 * @param value 初始输出值，与目标值单位相同
 */
void Class_Low_Pass::Reset(float value)
{
    Target = value;
    Out = value;
}

/**
 * @brief 每个采样周期更新一次，调用频率应与初始化时一致
 */
void Class_Low_Pass::TIM_Calculate_PeriodElapsedCallback()
{
    // 每周期只跟随目标值与上次输出之间的一部分差值
    const float error = Target - Out;
    Out += Low_Pass_Parameter * error;
}

/**
 * @brief 设置目标并完成一次滤波，同一周期无需再调用计算回调
 *
 * @param target 原始目标值
 * @return 滤波后的目标值
 */
float Class_Low_Pass::TIM_Calculate_GetOut(float target)
{
    Set_Target(target);
    TIM_Calculate_PeriodElapsedCallback();

    return Out;
}

