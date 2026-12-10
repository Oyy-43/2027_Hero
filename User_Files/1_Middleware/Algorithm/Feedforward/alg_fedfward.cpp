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
void Feedforward::Init(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min)
{
    Max_Out = __Max_Out;
    Joint_Parameters.J = __J;
    Joint_Parameters.B = __B;
    Joint_Parameters.F_c = __F_c;
    Joint_Parameters.Eps = __Eps;
    Joint_Parameters.Eps_min = __Eps_min;
    Feedforward_Output = 0.0f;
}

float Feedforward::Feedforward_Calculate(const float __Target_Accel, const float __Target_Omega)
{
    // 计算前馈输出
    const float friction_scale = Joint_Parameters.Eps > Joint_Parameters.Eps_min
                                    ? Joint_Parameters.Eps
                                    : Joint_Parameters.Eps_min;
    Feedforward_Output = Joint_Parameters.J * __Target_Accel + Joint_Parameters.B * __Target_Omega + Joint_Parameters.F_c * tanhf(__Target_Omega / friction_scale);
    // 限幅
    Basic_Math_Constrain(&Feedforward_Output, -Max_Out, Max_Out);
    return Feedforward_Output;
}
/* Function prototypes -------------------------------------------------------*/

