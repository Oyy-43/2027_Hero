/**
 * @file alg_smc.cpp
 * @author oyyp
 * @brief 滑膜控制器设计
 * @version 0.1
 * @date 2026-11-18 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "alg_smc.h"


/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void Class_SMC::Init(float C,float Eta,float K,float J,float __Sta,float __Err_Zone,float __Max_Out,BoundaryLayerType __type,SMC_Improvement_e __improvement)
{
    this->C = C;
    this->Eta = Eta;
    this->K = K;
    this->J = J;
    this->Sta = __Sta;
    this->Err_Zone = __Err_Zone;
    this->Max_Output = __Max_Out;
    this->type = __type;
    this->improvement = __improvement;
    this->Last_Err = 0.0f;
    this->Last_Target = 0.0f;
}

float Class_SMC::SMC_Calculate(float target,float current,float current_dot,float d_t)
{
    Error = target - current;
    Err_Dot = (Error - Last_Err) / d_t;
    Target_Dot = (target - Last_Target) / d_t;
    Target_DDot = (Target_Dot - Last_Target_Dot)/ d_t;
    S = C*Error + Err_Dot;

    if (fabs(Error) < Err_Zone)
    {
        Output = 0.0f;
    }
    else
    {
        switch (type)
        {
            case (Constant_rate):
            {
                Output = J * (C*Err_Dot + Target_DDot + Eta * SMC_Phi_Calculate(S));
                break;
            }
            case (Exponential_rate):
            {
                Output = J * (C*Err_Dot + Target_DDot + Eta * SMC_Phi_Calculate(S) + K * S);
                break;
            }
        }
    }

    //数据更新
    Last_Target = target;
    Last_Target_Dot = Target_Dot;
    Last_Err = Error;

    Basic_Math_Constrain(&Output, -Max_Output, Max_Output);
    return Output;
}

float Class_SMC::SMC_Phi_Calculate(float Current_S)
{
    if(Current_S > Sta)
    {
        return 1.0f;
    }
    else if (Current_S < -Sta)
    {
        return -1.0f;
    }
    else if (Current_S >= -Sta && Current_S <= Sta)
    {
        return Current_S / Sta;
    }
}
/* Function prototypes -------------------------------------------------------*/

