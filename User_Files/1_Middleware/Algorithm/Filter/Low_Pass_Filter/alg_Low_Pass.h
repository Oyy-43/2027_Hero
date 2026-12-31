#pragma once

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 一阶低通滤波器，每路独立目标使用一个实例
 */
class Class_Low_Pass
{
public:
    void Init(const float &sample_frequency, const float &cutoff_frequency);

    void Reset(float value);

    inline float Get_Out() const;

    inline void Set_Target(const float &target);

    void TIM_Calculate_PeriodElapsedCallback();

    float TIM_Calculate_GetOut(float target);

protected:
    // 滤波系数，范围 [0, 1]，越大则跟随越快
    float Low_Pass_Parameter = 0.0f;

    // 滤波输出，同时作为下一周期的历史值
    float Out = 0.0f;

    // 未滤波的目标值
    float Target = 0.0f;
};

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取最近一次滤波结果，不更新滤波状态
 */
inline float Class_Low_Pass::Get_Out() const
{
    return Out;
}

/**
 * @brief 设置原始目标值，在下一次计算回调中生效
 */
inline void Class_Low_Pass::Set_Target(const float &target)
{
    Target = target;
}

