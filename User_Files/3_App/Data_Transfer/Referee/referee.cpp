/**
 * @file referee.cpp
 * @author oyyp
 * @brief description
 * @version 0.1
 * @date 2026-11-23 0.1 init
 *
 * @copyright Copyright
 *
 */

/* Includes ------------------------------------------------------------------*/
#include "referee.h"


VTM_VT12_keyboard_mouse_data_t Referee_VTM_link::VT12_keyboard_mouse_data{};


/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
E_VTM_version Referee_VTM_link::Init(UART_HandleTypeDef *huart, E_VTM_version __VTM_version)
{
    VTM_version = __VTM_version;
    if(__VTM_version == VT12)
    {
        UART_Init(huart, &Referee_VTM_link::VTM_UART_Callback);
    }
    else if(__VTM_version == VT13)
    {
        // HAL_UART_Receive_DMA(huart,VT13_keyboard_mouse_data_t, sizeof(VT13_keyboard_mouse_data_t));
    }

    return VTM_version;
}

void Referee_VTM_link::VTM_UART_Callback(uint8_t *Buffer, uint16_t Length)
{
    for (uint16_t i = 0; i + 9 <= Length; )
    {
        Referee_UART_Data *tmp_buffer = (Referee_UART_Data *)(Buffer + i);

        if (tmp_buffer->Frame_Header != 0xA5) { i++; continue; }
        if (get_CRC8_check_sum((uint8_t *)tmp_buffer, 4, 0xFF) != tmp_buffer->CRC_8) { i++; continue; }
        if (i + 7 + tmp_buffer->Data_Length + 2 > Length) break;
        if (get_CRC16_check_sum((uint8_t *)tmp_buffer, 7 + tmp_buffer->Data_Length, 0xFFFF)
            != *(uint16_t *)((uint8_t *)tmp_buffer + 7 + tmp_buffer->Data_Length))
        { i += 9 + tmp_buffer->Data_Length; continue; }

        switch (tmp_buffer->Referee_Command_ID)
        {
        case VTM12_Command_ID:
            memcpy(&VT12_keyboard_mouse_data, tmp_buffer->Data, sizeof(VTM_VT12_keyboard_mouse_data_t));
            break;
        }
        i += 7 + tmp_buffer->Data_Length + 2;
    }
}
/* Function prototypes -------------------------------------------------------*/
