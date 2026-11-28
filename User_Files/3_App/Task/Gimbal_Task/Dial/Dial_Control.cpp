/**
 * @file Dial_Control.cpp
 * @author 
 * @brief 
 * @version 0.1
 * @date 2026-10-04 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "Dial_Control.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "cmsis_os2.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"
#include "2_Device/Motor/Motor_DM/drv_motor_dm.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/**
 * @brief 初始化拨盘模块，初始化电机，绑定信号源
 */
void Class_Dial::Dial_Init(Class_Motor_DM_Normal *__Dial_Motor_Pointer,bool *__Fire_Signal,bool *__Enable_Signal,const Class_Shoot *__Shoot_Control_Pointer)
{
    Dial_Motor_Pointer = __Dial_Motor_Pointer;
    Fire_Signal = __Fire_Signal;
    Enable_Signal = __Enable_Signal;
    Shoot_Control_Pointer = __Shoot_Control_Pointer;
    Dial_Status = Dial_Enable;
    Dial_Event = Dial_Event_None;
    State_Begin_Time_Us = SYS_Timestamp.Get_Now_Microsecond();
    Begin_Time = static_cast<float>(State_Begin_Time_Us) / 1000.0f;
    Current_Time = Begin_Time;
    State_time = 0.0f;
    ToZero_Signal = true;
    ToZero_Sample_Angle = NAN;
    Current_Target_Angle = 0.0f;
    Last_Target_Angle = 0.0f;
    Barrel_Heat = 0;
    // PID_Init(&Dial_Motor_Pointer->PID_Omega,27.0f, 3.0f, 0.0f, 0.001f,3.25f,6.5f,0.0f,7.5f,0,0,0,0,Integral_Limit);
    // PID_Init(&Dial_Motor_Pointer->PID_Angle,5.8f, 2.9f, 0.0f, 0.001f,37.5f,0.0125f,0.0,0.0f,0,0,0,0,Integral_Limit);
    PID_Init(&Dial_Motor_Pointer->PID_Omega,27.0f, 3.0f, 0.0f, 0.001f,4.0f,10.0f,0.0f,7.5f,0,0,0,0,Integral_Limit);
    PID_Init(&Dial_Motor_Pointer->PID_Angle,5.8f, 2.9f, 0.0f, 0.001f,40.0f,1.0f,0.0,0.0f,0,0,0,0,Integral_Limit);
}

/**
 * @brief 事件更新函数
 * @param none
 */
void Class_Dial::Dial_Event_update()
{
    Dial_Event = Dial_Event_None;

    if(*Enable_Signal == false)
    {
        *Fire_Signal = false;
        if(Dial_Status != Dial_Disenable)
        {
            Dial_Event = Dial_Event_Disenable;
        }
        return;
    }

    if(Dial_Status == Dial_Disenable && *Enable_Signal == true)
    {
        Dial_Event = Dial_Event_Enable;
        return;
    }

    if(*Fire_Signal == true)
    {
        *Fire_Signal = false;
        // if(Dial_Status == Dial_Enable && Barrel_Heat < (Barrel_Heat_Max-100) && Shoot_Control_Pointer->Get_Shoot_Speed_Up_Flag() == true)
        if(Dial_Status == Dial_Enable && Barrel_Heat < (Barrel_Heat_Max-100))
        {
            Dial_Event = Dial_Event_Fire;
            Current_Target_Angle = Last_Target_Angle + PI_3;
            return;
        }
    }

    if(Dial_Status == Dial_Fireing && Dial_Stuck_Check())
    {
        Dial_Event = Dial_Event_Stuck_Doubt;
        return;
    }

    if(Dial_Status == Dial_Stuck_Checking)
    {
        if(Dial_Stuck_Check() && State_time >= 500.0f)
        {
            Dial_Event = Dial_Event_Stuck_Confirm;
        }
        else if(!Dial_Stuck_Check())
        {
            Dial_Event = Dial_Event_Cancel;
        }
    }

    else if(Dial_Status == Dial_Fireing && (fabs(Dial_Motor_Pointer->PID_Angle.Err)<=0.0005))
    {
        Dial_Event = Dial_Event_FireDone;
        Barrel_Heat += 100;
        Last_Target_Angle = Current_Target_Angle;
    }
    
    else if(Dial_Status == Dial_StuckReleasing && (fabs(Dial_Motor_Pointer->PID_Angle.Err)<0.1))
    {
        Dial_Event = Dial_Event_StuckRealseDone;
    }
}

/**
 * @brief 根据反馈扭矩判断是否存在堵转嫌疑
 * @param none
 */
bool Class_Dial::Dial_Stuck_Check()
{
    return (fabs(Dial_Motor_Pointer->Get_Now_Torque()) >= Stuck_Torque);
}

/**
 * @brief 状态机运行函数
 * @param none
 */
void Class_Dial::Dial_FSM_Run()
{   
    const uint64_t current_time_us = SYS_Timestamp.Get_Now_Microsecond();
    Current_Time = static_cast<float>(current_time_us) / 1000.0f;
    State_time = static_cast<float>(current_time_us - State_Begin_Time_Us) / 1000.0f;

    if(ToZero_Signal)
    {
        return;
    }

    Dial_Event_update();
    const auto previous_status = Dial_Status;
    switch(Dial_Status)
    {
        case Dial_Disenable :
            switch(Dial_Event)
            {
                case Dial_Event_Enable :
                    Dial_Status = Dial_Enable;
                    break;
                case Dial_Event_Fire :
                    *Fire_Signal = false;
                    Dial_Status = Dial_Disenable;
                    break;
                default:
                    Dial_Status = Dial_Disenable;
                    break;
            }
        break;
        case Dial_Enable :
            switch(Dial_Event)
            {
                case Dial_Event_Disenable :
                    Dial_Status = Dial_Disenable;
                    break;
                case Dial_Event_Fire :
                    Dial_Status = Dial_Fireing;
                    break;
                default:
                    Dial_Status = Dial_Enable;
                    break;
            }
        break;
        case Dial_Fireing :
            switch(Dial_Event)
            {
                case Dial_Event_Disenable :
                    Dial_Status = Dial_Disenable;
                    break;
                case Dial_Event_FireDone :
                    Dial_Status = Dial_Enable;
                    break;
                case Dial_Event_Stuck_Doubt :
                    Dial_Status = Dial_Stuck_Checking;
                    break;
                default:
                    Dial_Status = Dial_Fireing;
                    break;
            }
        break;

        case Dial_Stuck_Checking :
            switch(Dial_Event)
            {
                case Dial_Event_Disenable :
                    Dial_Status = Dial_Disenable;
                    break;
                case Dial_Event_Stuck_Confirm :
                    Current_Target_Angle = Last_Target_Angle;
                    Dial_Status = Dial_StuckReleasing;
                    break;
                case Dial_Event_Cancel :
                    Dial_Status = Dial_Fireing;
                    break;
                default:
                    Dial_Status = Dial_Stuck_Checking;
                    break;
            }
        break;

        case Dial_StuckReleasing :
            switch(Dial_Event)
            {
                case Dial_Event_Disenable :
                    Dial_Status = Dial_Disenable;
                    break;
                case Dial_Event_StuckRealseDone :
                    Dial_Status = Dial_Enable;
                    break;
                default:
                    Dial_Status = Dial_StuckReleasing;
                    break;
            }
        break;
    }

    if(Dial_Status != previous_status)
    {
        State_Begin_Time_Us = SYS_Timestamp.Get_Now_Microsecond();
        Current_Time = static_cast<float>(State_Begin_Time_Us) / 1000.0f;
        Begin_Time = Current_Time;
        State_time = 0.0f;
    }
    Dial_Motor_Pointer->Set_Target_Angle(Current_Target_Angle);
}

/**
 * @brief 4310正向回零点函数
 * 
 */
void Class_Dial::Dial_Motor_ToZero()
{
    if(!ToZero_Signal)
    {
        return;
    }
    if(Dial_Motor_Pointer->Get_Control_Status() != Motor_DM_Control_Status_ENABLE)
    {
        ToZero_Sample_Angle = NAN;
        return;
    }
    if(isnan(ToZero_Sample_Angle))
    {
        ToZero_Sample_Angle = Dial_Motor_Pointer->Get_Now_Angle();
    }
    Current_Target_Angle = ceilf(ToZero_Sample_Angle / PI_3) * PI_3;
    Dial_Motor_Pointer->Set_Target_Angle(Current_Target_Angle);
    Dial_Motor_Pointer->TIM_Send_PeriodElapsedCallback();
    if(Dial_Motor_Pointer->PID_Angle.abs_Err <= 0.0005f)
    {
        ToZero_Signal = false;
        Last_Target_Angle = Current_Target_Angle;
        Dial_Motor_Pointer->Set_Nearest_Flag(true);
    }
}


void Class_Dial::Dial_Run()
{
    switch(ToZero_Signal)
    {
        case true:
        Dial_Motor_ToZero();
        break;
        case false:
        Dial_Motor_Pointer->TIM_Send_PeriodElapsedCallback();
        break;
    }
}


void Class_Dial::Barrel_Heat_Update_100ms()
{
    static int mod100 = 0;
    mod100++;
    if(mod100 == 100)
    {
        mod100 = 0;
        Barrel_Heat = fmaxf(Barrel_Heat - Barrel_Heat_Cooling, 0.0f);
    }
}

/* Function prototypes -------------------------------------------------------*/
