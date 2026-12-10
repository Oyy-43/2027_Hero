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
#include "alg_basic.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void Class_SMC::Init(float C,float Eta,float K,float J,float __Sta,float __Err_Zone,float __Max_Out,
        float __Beta,float __Y1,float __Y2,
        SMC_Control_Type __control_type,ReachingLawType __reaching_type,BoundaryLayerType __boundary_type,SMC_Improvement_e __improvement)
{
    this->C = C;
    this->Eta = Eta;
    this->K = K;
    this->J = J;
    this->Sta = __Sta;
    this->Err_Zone = __Err_Zone;
    this->Max_Output = __Max_Out;
    this->Beta = __Beta;
    if(__Y1 < 1.0f)
    {
        this->Y1 = 1.0f;
    }
    else
    {
        this->Y1 = __Y1;
    }
    if ((__Y2 <= 1.0f)||(__Y2 >= 2.0f))
    {
        this->Y2 = 1.5f;
    }
    else
    {
        this->Y2 = __Y2;
    }
    this->Control_Type = __control_type;
    this->improvement = __improvement;
    this->Last_Err = 0.0f;
    this->Last_Target = 0.0f;
    this->Last_Target_Dot = 0.0f;
    this->Target_Dot = 0.0f;
    this->Target_DDot = 0.0f;

    ReachingType = __reaching_type;
    Boundarytype = __boundary_type;

}

float Class_SMC::SMC_Calculate(float target,float current,float current_dot,float d_t,float Angle_Period)
{
    Target = target;
    Error = target - current;
    switch (Control_Type)
    {
        case SMC_Control_Type_Position:
        {
            float target_delta = target - Last_Target;
            if (Angle_Period > 0.0f)
            {
                Error = Basic_Math_Modulus_Normalization(Error, Angle_Period);
                target_delta = Basic_Math_Modulus_Normalization(target_delta, Angle_Period);
            }
            Target_Dot = target_delta;
            Target_DDot = Target_Dot - Last_Target_Dot;
            Err_Dot = Target_Dot - current_dot;

            if ((improvement & NFTSMC) && (Beta > 0.0f))
            {
                S = Error + C*powf(fabs(Error), Y1)*Basic_Math_Sign(Error) + Beta * powf(fabs(Err_Dot), Y2)*Basic_Math_Sign(Err_Dot);
            }
            else
            {
                S = C * Error + Err_Dot;
            }

            Last_Target = target;
            Last_Target_Dot = Target_Dot;
            Last_Err = Error;
            break;
        }
        case SMC_Control_Type_Velocity:
            S = Error;
            break;
        default:
            Output = 0.0f;
            return Output;
    }

    if (fabs(Error) < Err_Zone)
    {
        Output = 0.0f;
    }
    else
    {
        switch (ReachingType)
        {
            case (Constant_rate):
            {
                switch (Control_Type)
                {
                    case SMC_Control_Type_Position:
                    {
                        if((improvement & NFTSMC) && (Beta > 0.0f))
                        {
                            Output = J * (Target_DDot + (powf(fabs(Err_Dot), 2-Y2)*Basic_Math_Sign(Err_Dot)*(1+C*Y1*powf(fabs(Error), Y1-1)))/(Beta*Y2)+Eta * SMC_Phi_Calculate(S));
                        }
                        else
                        {
                            Output = J * (C * Err_Dot + Target_DDot + Eta * SMC_Phi_Calculate(S));
                        }
                        break;
                    }
                    case SMC_Control_Type_Velocity:
                    {
                        Output = J * (Eta * SMC_Phi_Calculate(S));
                        break;
                    }
                    default:
                        Output = 0.0f;
                        break;
                }
                break;
            }
            case (Exponential_rate):
            {
                switch (Control_Type)
                {
                    case SMC_Control_Type_Position:
                    {
                        if((improvement & NFTSMC) && (Beta > 0.0f))
                        {
                            Output = J * (Target_DDot + (powf(fabs(Err_Dot), 2-Y2)*Basic_Math_Sign(Err_Dot)*(1+C*Y1*powf(fabs(Error), Y1-1)))/(Beta*Y2)+Eta * SMC_Phi_Calculate(S)+K*S);
                        }
                        else
                        {
                            Output = J * (C * Err_Dot + Target_DDot + Eta * SMC_Phi_Calculate(S) + K * S);
                        }
                        break;
                    }
                    case SMC_Control_Type_Velocity:
                    {
                        Output = J * (Eta * SMC_Phi_Calculate(S) + K * S);
                        break;
                    }
                    default:
                        Output = 0.0f;
                        break;
                }
                break;
            }
            default:
                Output = 0.0f;
                break;
        }
    }

    Basic_Math_Constrain(&Output, -Max_Output, Max_Output);
    return Output;
}

float Class_SMC::SMC_Phi_Calculate(float Current_S)
{
    switch (Boundarytype)
    {
        case (Sign):
            {
                if(Current_S > 0.0f)
                {
                    return 1.0f;
                }
                else if (Current_S < 0.0f)
                {                   
                    return -1.0f;
                }
                else
                {
                    return 0.0f;
                }
            }
            break;
        case (Saturated):
            {
                if (!(Sta > 0.0f))
                {
                    return 0.0f;
                }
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
                return 0.0f;
            }
            break;
        default:
            return 0.0f;
            break;
    }
}


/* Function prototypes -------------------------------------------------------*/

