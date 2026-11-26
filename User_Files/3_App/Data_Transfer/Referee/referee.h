#pragma once 
/* Includes ------------------------------------------------------------------*/
#include "drv_uart.h"
#include "main.h"
#include "1_Middleware/Algorithm/CRC8_CRC16/CRC8_CRC16.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 裁判系统源数据
 *
 */
typedef struct
{
    uint8_t  Frame_Header;
    uint16_t Data_Length;
    uint8_t  Sequence;
    uint8_t  CRC_8;
    uint16_t Referee_Command_ID;
    uint8_t  Data[121];
} __attribute__((packed)) Referee_UART_Data;


//VT12的数据结构,命令码为0x0304
typedef struct
{
    int16_t  mouse_x;                    //鼠标x轴移动速度
    int16_t  mouse_y;                    //鼠标y轴移动速度
    int16_t  mouse_z;                    //鼠标滚轮移动速度
    int8_t   left_button_down;           //左键按下情况
    int8_t   right_button_down;          //右键按下情况
    uint16_t keyboard_value;             //键盘按键值
    uint16_t reserved : 2;               //保留位
    uint16_t CRC_16;                     //CRC16校验码
} __attribute__((packed)) VTM_VT12_keyboard_mouse_data_t;

enum Referee_Command_ID
{
    VTM12_Command_ID = 0x0304,
};

enum E_VTM_version
{
    VT12 = 0,
    VT13,
};

class Referee_VTM_link
{
public:
    E_VTM_version Init(UART_HandleTypeDef *huart, E_VTM_version __VTM_version = VT12);

    static void VTM_UART_Callback(uint8_t *Buffer, uint16_t Length);

    static VTM_VT12_keyboard_mouse_data_t VT12_keyboard_mouse_data;

    inline E_VTM_version Get_VTM_version() const;

    inline VTM_VT12_keyboard_mouse_data_t* Get_VT12_keyboard_mouse_data() const;

private:
    E_VTM_version VTM_version;
    
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/
inline E_VTM_version Referee_VTM_link::Get_VTM_version() const
{
    return VTM_version;
}

inline VTM_VT12_keyboard_mouse_data_t* Referee_VTM_link::Get_VT12_keyboard_mouse_data() const
{
    return &VT12_keyboard_mouse_data;
}
