/**
 * @file Chassis_LiftControl.cpp
 * @author oyyp
 * @brief description
 * @version 0.1
 * @date 2026-10-30 0.1 init
 *
 * @copyright Copyright
 *
 */

/* Includes ------------------------------------------------------------------*/
#include "Chassis_LiftControl.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

void Class_Chassis_LiftControl::Lift_Init()
{
    FsmStatus.Status = Chassis_status_IDLE;
    FsmStatus.Event = Chassis_event_NONE;
    FsmStatus.State_time = 0;
    FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
    FsmStatus.Current_time = FsmStatus.Begin_time;
}

void Class_Chassis_LiftControl::Lift_Run()
{
    Lift_Event_Update();
    switch (FsmStatus.Status)
    {
        //默认状态，底盘腿部电机不输出力矩,等待使能
        case Chassis_status_IDLE:
        switch (FsmStatus.Event)
        {
            case Chassis_event_NONE:
                Motor_DM_6216[0].Set_Control_Torque(0.0f);
                Motor_DM_6216[1].Set_Control_Torque(0.0f);
                Motor_DM_6216[2].Set_Control_Torque(0.0f);
                Motor_DM_6216[3].Set_Control_Torque(0.0f);
                FsmStatus.Status = Chassis_status_IDLE;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_StandUp:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_StandUping;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_DownChange:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownChanging;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
            default:
                break;    
        }
        break;
        //前抬升中状态，等待前抬升完成
        case Chassis_status_Prone:
        switch (FsmStatus.Event)
        {
            case Chassis_event_StandUp:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_StandUping;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;

            case Chassis_event_DownChange:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownChanging;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
            default:
                break;
        }
        break;
        //前抬升完成状态，可以后伸展
        case Chassis_status_StandUping:
        switch (FsmStatus.Event)
        {
            case Chassis_event_StandUpdone:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_StandUp;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break;
        }
        break;
        //整体抬升中状态，等待整体抬升完成
        case Chassis_status_StandUp:
        switch (FsmStatus.Event)
        {
            case Chassis_event_Check:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_Checking;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_DownChange:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownChanging;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break;
        }
        break;
        //整体抬升完成状态，可以让前腿回0
        case Chassis_status_Checking:
        switch (FsmStatus.Event)
        {
            case Chassis_event_FrontOvertorque:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_Frontlifting;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_Back_Reset:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                FsmStatus.Status = Chassis_status_Proning;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_DownChange:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownChanging;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break;
        }
        break;
        //前腿回0完成
        case Chassis_status_Frontlifting:
        switch (FsmStatus.Event)
        {
            case Chassis_event_Frontliftdone:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(0.0f));
                FsmStatus.Status = Chassis_status_FrontliftDone;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break; 
        }
        break;
        //前腿回0完成状态，可以让后伸收回
        case Chassis_status_FrontliftDone:
        switch (FsmStatus.Event)
        {
            case Chassis_event_BackOvertorque:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                FsmStatus.Status = Chassis_status_Backlifting;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_Back_Reset:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_Backlifting;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_DownChange:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownChanging;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break; 
        }
        break;
        //后伸展收回状态，等待后伸展收回完成
        case Chassis_status_Backlifting:
        switch (FsmStatus.Event)
        {
            case Chassis_event_Backliftdone:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                FsmStatus.Status = Chassis_status_Prone;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break; 
        }
        break;
        case Chassis_status_DownChanging:
        switch (FsmStatus.Event)
        {
            case Chassis_event_DownChangedone:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_DownDone;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break; 
        }
        case Chassis_status_DownDone:
        switch (FsmStatus.Event)
        {
            case Chassis_event_StandUp:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Front_Down_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Back_Down_Angle));
                FsmStatus.Status = Chassis_status_StandUping;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            case Chassis_event_Back_Reset:
                Motor_DM_6216[0].Set_Target_Angle(Motor_DM_6216[0].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[1].Set_Target_Angle(Motor_DM_6216[1].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[2].Set_Target_Angle(Motor_DM_6216[2].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                Motor_DM_6216[3].Set_Target_Angle(Motor_DM_6216[3].Order_Low_Pass.TIM_Calculate_GetOut(Lift_Angle));
                FsmStatus.Status = Chassis_status_Proning;
                FsmStatus.Begin_time = SYS_Timestamp.Get_Now_Microsecond();
                FsmStatus.State_time = 0;
                break;
            default:
                break; 
        }
        default:
            break;
    }
}

void Class_Chassis_LiftControl::Lift_Event_Update()
{
    FsmStatus.Current_time = SYS_Timestamp.Get_Now_Microsecond();
    FsmStatus.State_time = FsmStatus.Current_time - FsmStatus.Begin_time;
    FsmStatus.Event = Chassis_lift_event_NONE;
    if(FsmStatus.Status == Chassis_status_IDLE && (Class_C2G_Communication.Return_Chassis_TargetStatus()) == Chassis_TargetStatus_Frontlift)
    {
        FsmStatus.Event = Chassis_lift_event_Front_UP;
    }
    if(FsmStatus.Status == Chassis_lift_status_Front_Uping)
    {
        bool left_get = Lift_Position_Check(Chassis_lift_motor_FrontLeft);
        bool right_get = Lift_Position_Check(Chassis_lift_motor_FrontRight);
        if(left_get && right_get)
        {
            FsmStatus.Event = Chassis_lift_event_Front_UPdone;
        }
    }
    if(FsmStatus.Status == Chassis_lift_status_Front_Up && (Class_C2G_Communication.Return_Chassis_TargetStatus()) == Chassis_TargetStatus_FrontliftBacklift)
    {
        FsmStatus.Event = Chassis_lift_event_Lift_UP;
    }
    if(FsmStatus.Status == Chassis_lift_status_Lift_Uping)
    {
        bool left_get = Lift_Position_Check(Chassis_lift_motor_FrontLeft);
        bool right_get = Lift_Position_Check(Chassis_lift_motor_FrontRight);
        bool back_get = Lift_Position_Check(Chassis_lift_motor_Back);
        if(left_get && right_get && back_get)
        {
            FsmStatus.Event = Chassis_lift_event_Lift_UPdone;
        }
    }
    if(FsmStatus.Status == Chassis_lift_status_Lift_Up && (Class_C2G_Communication.Return_Chassis_TargetStatus()) == Chassis_TargetStatus_FrontDoneBacklift)
    {
        FsmStatus.Event = Chassis_lift_event_Front_Down;
    }
    if(FsmStatus.Status == Chassis_lift_status_Front_Downing )
    {
        bool left_get = Lift_Position_Check(Chassis_lift_motor_FrontLeft);
        bool right_get = Lift_Position_Check(Chassis_lift_motor_FrontRight);
        if(left_get && right_get)
        {
            FsmStatus.Event = Chassis_lift_event_Front_DownDone;
        }
    }
    if(FsmStatus.Status == Chassis_lift_status_Front_Down && (Class_C2G_Communication.Return_Chassis_TargetStatus()) == Chassis_TargetStatus_Idle)
    {
        FsmStatus.Event = Chassis_lift_event_Back_Revoke; 
    }
    if(FsmStatus.Status == Chassis_lift_status_Back_Revoking && Lift_Position_Check(Chassis_lift_motor_Back))
    {
        FsmStatus.Event = Chassis_lift_event_Back_Reset;
    }
}


bool Class_Chassis_LiftControl::Lift_Position_Check(ChassisLift_MotorEnum __Motor_Enum)
{
    Class_Motor_DM_Normal &tmp_motor = Motor_DM_6216[__Motor_Enum];

    float tmp_angle_err = Basic_Math_Modulus_Normalization(tmp_motor.Get_Target_Angle() - tmp_motor.Get_Now_Angle(),
                                                          2.0f * tmp_motor.Get_Angle_Max());

    return (ABS(tmp_angle_err) < Position_threshold);
}

/* Function prototypes -------------------------------------------------------*/



