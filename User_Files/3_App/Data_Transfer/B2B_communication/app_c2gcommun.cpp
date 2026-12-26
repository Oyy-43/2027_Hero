/**
 * @file app_c2gcommun.cpp
 * @author oyyp
 * @brief description
 * @version 0.1
 * @date 2026-12-21 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "app_c2gcommun.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"
#include "2_Device/Motor/Motor_LK/drv_motor_lk.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void Class_B2B_Communication::Init(E_boardtype __boardtype, FDCAN_HandleTypeDef *hcan,const uint8_t &__CAN_Rx_ID, const uint8_t &__CAN_Tx_ID)
{
    Parameters.boardtype = __boardtype;
    Parameters.hcan = hcan;
    Parameters.CAN_Rx_ID = __CAN_Rx_ID;
    Parameters.CAN_Tx_ID = __CAN_Tx_ID;
}

void Class_B2B_Communication::unpacked_data(uint8_t *Buffer)
{
    if (Buffer == nullptr)
    {
        return;
    }

    G2C_Receiveddata1.Right_Joystick_X = static_cast<int16_t>((static_cast<uint16_t>(Buffer[0]) << 8) |static_cast<uint16_t>(Buffer[1]));
    G2C_Receiveddata1.Right_Joystick_Y = static_cast<int16_t>((static_cast<uint16_t>(Buffer[2]) << 8) |static_cast<uint16_t>(Buffer[3]));
    G2C_Receiveddata1.Chassis_TargetStatus =static_cast<E_Chassis_targetstatus>(Buffer[4]);
    G2C_Receiveddata1.Chassis_TargetMode =static_cast<Enum_Chassis_Control_Mode>(Buffer[5]);
    G2C_Receiveddata1.yaw_encoder = static_cast<uint16_t>((static_cast<uint16_t>(Buffer[6]) << 8) |static_cast<uint16_t>(Buffer[7]));

    const float encoder_angle = (float)G2C_Receiveddata1.yaw_encoder * Encoder_To_Rad_16Bit;
    G2C_Receiveddata1.Yaw_Angle = fmodf(2.0f * PI - encoder_angle, 2.0f * PI);
    if (G2C_Receiveddata1.Yaw_Angle < 0.0f)
    {
        G2C_Receiveddata1.Yaw_Angle += 2.0f * PI;
    }
}

void Class_B2B_Communication::unpacked_data2(uint8_t *Buffer)
{
    if (Buffer == nullptr)
    {
        return;
    }

    G2C_Receiveddata2.Left_Knob = static_cast<int16_t>((static_cast<uint16_t>(Buffer[0]) << 8) |static_cast<uint16_t>(Buffer[1]));
}
/* Function prototypes -------------------------------------------------------*/

