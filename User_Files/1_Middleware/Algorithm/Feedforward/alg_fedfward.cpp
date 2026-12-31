/**
 * @file alg_feedwardcal.cpp
 * @author oyyp
 * @brief 计算前馈扭矩输入
 * @version 0.1
 * @date 2026-12-10 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "alg_fedfward.h"


/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void Feedforward::Init(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min,
    const float __K, const float __Gama , const float __Gravity_Maxout)
{
    Max_Out = __Max_Out;
    Joint_Parameters.J = __J;
    Joint_Parameters.B = __B;
    Joint_Parameters.F_c = __F_c;
    Joint_Parameters.Eps = __Eps;
    Joint_Parameters.Eps_min = __Eps_min;
    Gravity_Parameters.K = __K;
    Gravity_Parameters.Gama = __Gama;
    Gravity_Parameters.Maxout = __Gravity_Maxout;
    Gravity_Output = 0.0f;
    Joint_Output = 0.0f;
    Feedforward_Output = 0.0f;
}

void Feedforward::Reset(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min,
    const float __K, const float __Gama , const float __Gravity_Maxout)
{
    Max_Out = __Max_Out;
    Joint_Parameters.J = __J;
    Joint_Parameters.B = __B;
    Joint_Parameters.F_c = __F_c;
    Joint_Parameters.Eps = __Eps;
    Joint_Parameters.Eps_min = __Eps_min;
    Gravity_Parameters.K = __K;
    Gravity_Parameters.Gama = __Gama;
    Gravity_Parameters.Maxout = __Gravity_Maxout;
    Gravity_Output = 0.0f;
    Joint_Output = 0.0f;
    Feedforward_Output = 0.0f;
}

float Feedforward::Feedforward_Calculate(const float __Target_Accel, const float __Target_Omega, const float __Beta)
{
    if (!isfinite(__Target_Accel) || !isfinite(__Target_Omega) || !isfinite(__Beta))
    {
        Joint_Output = 0.0f;
        Gravity_Output = 0.0f;
        Feedforward_Output = 0.0f;
        return Feedforward_Output;
    }

    // 计算前馈输出
    const float friction_scale = Joint_Parameters.Eps > Joint_Parameters.Eps_min
                                    ? Joint_Parameters.Eps
                                    : Joint_Parameters.Eps_min;
    const float friction_output = (Joint_Parameters.F_c != 0.0f && isfinite(friction_scale) && friction_scale > 0.0f)
                                      ? Joint_Parameters.F_c * tanhf(__Target_Omega / friction_scale)
                                      : 0.0f;
    Joint_Output = Joint_Parameters.J * __Target_Accel + Joint_Parameters.B * __Target_Omega + friction_output;
    Gravity_Output = Gravity_Parameters.K * cosf(Gravity_Parameters.Gama + __Beta);

    if (!isfinite(Joint_Output) || !isfinite(Gravity_Output) || !isfinite(Max_Out) || Max_Out < 0.0f ||
        !isfinite(Gravity_Parameters.Maxout) || Gravity_Parameters.Maxout < 0.0f)
    {
        Joint_Output = 0.0f;
        Gravity_Output = 0.0f;
        Feedforward_Output = 0.0f;
        return Feedforward_Output;
    }

    Basic_Math_Constrain(&Gravity_Output, -Gravity_Parameters.Maxout, Gravity_Parameters.Maxout);

    Feedforward_Output = Gravity_Output + Joint_Output;
    if (!isfinite(Feedforward_Output))
    {
        Feedforward_Output = 0.0f;
        return Feedforward_Output;
    }

    // 限幅
    Basic_Math_Constrain(&Feedforward_Output, -Max_Out, Max_Out);
    return Feedforward_Output;
}
/* Function prototypes -------------------------------------------------------*/

