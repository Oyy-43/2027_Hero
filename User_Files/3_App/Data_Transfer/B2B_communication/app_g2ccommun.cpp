/**
 * @file app_g2ccommun.cpp
 * @author oyyp
 * @brief description
 * @version 0.1
 * @date 2026-12-16 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "app_g2ccommun.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"
#include "3_App/Task/Gimbal_Task/Gimbal_Task.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
uint8_t G2C_remotecontrol_data[8] = {0};
uint8_t G2C_remotecontrol_data2[8] = {0};
/* Private function declarations ---------------------------------------------*/
void Class_B2B_Communication::Init(E_boardtype __boardtype, FDCAN_HandleTypeDef *hcan,const uint8_t &__CAN_Rx_ID, const uint8_t &__CAN_Tx_ID)
{
    Parameters.boardtype = __boardtype;
    Parameters.hcan = hcan;
    Parameters.CAN_Rx_ID = __CAN_Rx_ID;
    Parameters.CAN_Tx_ID = __CAN_Tx_ID;
}

void Class_B2B_Communication::send_data()
{
    switch(Parameters.boardtype)
    {
        case Gimbal_Board:
        {
            //发送遥控器数据和底盘目标状态值
            Send_RemoteControl_Data();
            Send_RemoteControl_Data2();
        }
        break;
        default:
        break;
    }
}

void Class_B2B_Communication::unpacked_data(FDCAN_RxHeaderTypeDef &Header)
{
    switch(Parameters.boardtype)
    {
        case Gimbal_Board:
        {

        }
        break;
        default:
        break;
    }
}


E_Chassis_targetstatus Class_B2B_Communication::Decide_Chassis_TargetStatus()
{
    if(RC_Data_Transfer.Botton1_Status == false && RC_Data_Transfer.Botton2_Status == false)
    {
        Chassis_TargetStatus = Chassis_TargetStatus_Idle;
    }
    else if(RC_Data_Transfer.Botton1_Status == true && RC_Data_Transfer.Botton2_Status == false)
    {
        Chassis_TargetStatus = Chassis_TargetStatus_Frontlift;
    }
    else if(RC_Data_Transfer.Botton1_Status == true && RC_Data_Transfer.Botton2_Status == true)
    {
        Chassis_TargetStatus = Chassis_TargetStatus_FrontliftBacklift;
    }
    else if(RC_Data_Transfer.Botton1_Status == false && RC_Data_Transfer.Botton2_Status == true)
    {
        Chassis_TargetStatus = Chassis_TargetStatus_FrontDoneBacklift;
    }
    return Chassis_TargetStatus;
}

Enum_Chassis_Control_Mode Class_B2B_Communication::Decide_Chassis_TargetMode()
{

    if(RC_Data_Transfer.Lever_SB_Status != Lever_DOWN)
    {
        Chassis_TargetMode = Chassis_Control_Mode_Stop;
    }
    else
    {
        if(RC_Data_Transfer.Lever_SC_Status == Lever_MID)
        {
            Chassis_TargetMode = Chassis_Control_Mode_Normal;
        }
        else if(RC_Data_Transfer.Lever_SC_Status == Lever_UP)
        {
            Chassis_TargetMode = Chassis_Control_Mode_Follow;
        }
        else if(RC_Data_Transfer.Lever_SC_Status == Lever_DOWN)
        {
            Chassis_TargetMode = Chassis_Control_Mode_Gyring;
        }
    }
    return Chassis_TargetMode;
}

void Class_B2B_Communication::Send_RemoteControl_Data()
{
    const uint16_t yaw_encoder = Motor_Yaw_MG6010E.Get_Now_Encoder();

    G2C_remotecontrol_data[0] = (uint8_t)(RC_Data_Transfer.Right_Joystick_X >> 8);
    G2C_remotecontrol_data[1] = (uint8_t)(RC_Data_Transfer.Right_Joystick_X & 0xFF);
    G2C_remotecontrol_data[2] = (uint8_t)(RC_Data_Transfer.Right_Joystick_Y >> 8);
    G2C_remotecontrol_data[3] = (uint8_t)(RC_Data_Transfer.Right_Joystick_Y & 0xFF);
    G2C_remotecontrol_data[4] = Decide_Chassis_TargetStatus();
    G2C_remotecontrol_data[5] = Decide_Chassis_TargetMode();
    G2C_remotecontrol_data[6] = (uint8_t)(yaw_encoder >> 8);
    G2C_remotecontrol_data[7] = (uint8_t)(yaw_encoder & 0xFF);
    CAN_Transmit_Data(Parameters.hcan, Parameters.CAN_Tx_ID, G2C_remotecontrol_data, 8);
}

void Class_B2B_Communication::Send_RemoteControl_Data2()
{
    G2C_remotecontrol_data2[0] = (uint8_t)(RC_Data_Transfer.Left_Knob >> 8);
    G2C_remotecontrol_data2[1] = (uint8_t)(RC_Data_Transfer.Left_Knob & 0xFF);
    G2C_remotecontrol_data2[2] = 0;
    G2C_remotecontrol_data2[3] = 0;
    G2C_remotecontrol_data2[4] = 0;
    G2C_remotecontrol_data2[5] = 0;
    G2C_remotecontrol_data2[6] = 0;
    G2C_remotecontrol_data2[7] = 0;

    CAN_Transmit_Data(Parameters.hcan, Parameters.CAN_Tx_ID+1, G2C_remotecontrol_data2, 8);
}
/* Function prototypes -------------------------------------------------------*/

