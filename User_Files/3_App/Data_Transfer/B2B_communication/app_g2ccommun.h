#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "app_g2ccommun.h"
#include "1_Middleware/Driver/CAN/drv_can.h"

/* Exported macros -----------------------------------------------------------*/


/* Exported types ------------------------------------------------------------*/
enum E_boardtype
{
    Gimbal_Board = 0,
    Chassis_Board,
};

enum E_Chassis_targetstatus
{
    Chassis_TargetStatus_Idle = 0,
    Chassis_TargetStatus_Frontlift,
    Chassis_TargetStatus_FrontliftBacklift,
    Chassis_TargetStatus_FrontDoneBacklift,
};

/**
 * @brief 底盘控制模式
 *
 */
enum Enum_Chassis_Control_Mode
{
    Chassis_Control_Mode_Stop = 0,
    Chassis_Control_Mode_Normal,
    Chassis_Control_Mode_Follow,
    Chassis_Control_Mode_Gyring,
};

struct S_communication_parameters
{
    E_boardtype boardtype;
    FDCAN_HandleTypeDef *hcan;
    uint8_t CAN_Rx_ID;
    uint8_t CAN_Tx_ID;
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
extern uint8_t G2C_remotecontrol_data[8];

class Class_B2B_Communication
{
public:
    void Init(E_boardtype __boardtype, FDCAN_HandleTypeDef *hcan,const uint8_t &__CAN_Rx_ID, const uint8_t &__CAN_Tx_ID);

    void send_data();

    void unpacked_data(FDCAN_RxHeaderTypeDef &Header);

    inline uint8_t Return_Rx_ID();
    //云台发送数据

        //决策底盘状态
    E_Chassis_targetstatus Decide_Chassis_TargetStatus();
        //决策底盘模式
    Enum_Chassis_Control_Mode Decide_Chassis_TargetMode();
        //发送遥控器数据
    void Send_RemoteControl_Data();

    void Send_RemoteControl_Data2();

private:
    //该通讯类绑定的板子类型和CAN句柄
    S_communication_parameters Parameters;
    
    //云台版目标发送数据
    E_Chassis_targetstatus Chassis_TargetStatus = Chassis_TargetStatus_Idle;

    Enum_Chassis_Control_Mode Chassis_TargetMode = Chassis_Control_Mode_Normal;
};

/* Exported function declarations --------------------------------------------*/
inline uint8_t Class_B2B_Communication::Return_Rx_ID()
{
    return Parameters.CAN_Rx_ID;
}
