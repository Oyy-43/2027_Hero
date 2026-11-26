#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "3_App/Data_Transfer/Referee/referee.h"

/* Exported macros -----------------------------------------------------------*/
#define Free         (0U)         //鼠标键盘未按下
#define Press        (1U)         //鼠标键盘按下
/* Exported types ------------------------------------------------------------*/
enum Enum_status_e
{
    Status_Release = 0,
    Status_Press,
};

typedef struct
{
    Enum_status_e status;
    uint32_t press_time;
}keyboard_status_s;

enum Enum_Key_Status
{
    FREE = 0,
    TRIG_FREE_PRESSED,
    TRIG_PRESSED_FREE,
    PRESSED,    
};

enum Enum_press_status_e
{
    Press_status_Free= 0,               //空闲状态
    Press_status_Pressed,               //按下状态
    Press_status_Click,                 //单击状态
    Press_status_Hold,                  //长按状态
};

struct referee_control_status_s
{
    keyboard_status_s mouse_right_press_status;

    //键鼠控制信息
    float mouse_x;                                          //鼠标X轴移动速度 
    float mouse_y;                                          //鼠标Y轴移动速度
    float mouse_z;                                          //鼠标Z轴移动速度

    bool mouse_left_key_status;                             //鼠标左键状态
    bool mouse_last_left_key_status;                        //鼠标左键状态
    Enum_Key_Status mouse_left_key_event;                   //鼠标左键

    bool mouse_right_key_status;                            //鼠标右键状态
    bool mouse_last_right_key_status;                       //鼠标右键状态
    Enum_Key_Status mouse_right_key_event;                  //鼠标右键    
    /*
    bit 0： W 键                bit 8： R 键
    bit 1： S 键                bit 9： F 键
    bit 2： A 键                bit 10： G 键
    bit 3： D 键                bit 11： Z 键
    bit 4： Shift 键            bit 12： X 键
    bit 5： Ctrl 键             bit 13： C 键
    bit 6： Q 键                bit 14： V 键
    bit 7： E 键                bit 15： B 键
    */
    bool key_board_status[3][16];                            //16个按键当前状态
    bool key_board_last_status[3][16];                       //16个按键上次状态
    Enum_Key_Status key_board_event[3][16];                  //16个按键触发事件

    uint8_t key_count[3][16];                                //按键计数

    Enum_press_status_e mouse_left_key_press_status,mouse_right_key_press_status;           //鼠标左右键按键状态
};

class referee_VTM_data
{
public:
    void Init(UART_HandleTypeDef *huart,E_VTM_version __VTM_version,referee_control_status_s* __Kb_Data);

    void Get_Referee_VTM12_data();

    void Referee_VTM12_data_update();

    void VTM_link_Data_update();

private:
    E_VTM_version VTM_version;

    VTM_VT12_keyboard_mouse_data_t* VT12_KM_data =NULL;

    referee_control_status_s* Kb_Data = NULL;
};  
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

