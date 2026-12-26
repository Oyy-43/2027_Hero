#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "1_Middleware/Chassis_Control/chassis_control.h"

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
 * @brief 云台向底盘发送的数据
 * 
 */
struct S_G2Ccommundata
{
    int16_t Right_Joystick_X;
    int16_t Right_Joystick_Y;
    E_Chassis_targetstatus Chassis_TargetStatus;
    Enum_Chassis_Control_Mode Chassis_TargetMode;
    uint16_t yaw_encoder;
    float Yaw_Angle;
};

struct S_G2Ccommundata2
{
    int16_t Left_Knob;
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
class Class_B2B_Communication
{
public:
    void Init(E_boardtype __boardtype, FDCAN_HandleTypeDef *hcan,const uint8_t &__CAN_Rx_ID, const uint8_t &__CAN_Tx_ID);

    void send_data();

    void unpacked_data(uint8_t *Buffer);

    void unpacked_data2(uint8_t *Buffer);

    inline uint8_t Return_Rx_ID();

    inline int16_t Return_Right_Joystick_X();

    inline int16_t Return_Right_Joystick_Y();

    inline int16_t Return_Left_Knob();

    inline E_Chassis_targetstatus Return_Chassis_TargetStatus();

    inline Enum_Chassis_Control_Mode Return_Chassis_TargetMode();

    inline float Return_Yaw_Angle();

private:
    //该通讯类绑定的板子类型和CAN句柄
    S_communication_parameters Parameters;
    
    //底盘板接收数据
    S_G2Ccommundata G2C_Receiveddata1;

    S_G2Ccommundata2 G2C_Receiveddata2;
};
/* Exported function declarations --------------------------------------------*/
inline uint8_t Class_B2B_Communication::Return_Rx_ID()
{
    return Parameters.CAN_Rx_ID;
}

inline int16_t Class_B2B_Communication::Return_Right_Joystick_X()
{
    return G2C_Receiveddata1.Right_Joystick_X;
}

inline int16_t Class_B2B_Communication::Return_Right_Joystick_Y()
{
    return G2C_Receiveddata1.Right_Joystick_Y;
}

inline int16_t Class_B2B_Communication::Return_Left_Knob()
{
    return G2C_Receiveddata2.Left_Knob;
}

inline E_Chassis_targetstatus Class_B2B_Communication::Return_Chassis_TargetStatus()
{
    return G2C_Receiveddata1.Chassis_TargetStatus;
}

inline Enum_Chassis_Control_Mode Class_B2B_Communication::Return_Chassis_TargetMode()
{
    return G2C_Receiveddata1.Chassis_TargetMode;
}

inline float Class_B2B_Communication::Return_Yaw_Angle()
{
    return G2C_Receiveddata1.Yaw_Angle;
}