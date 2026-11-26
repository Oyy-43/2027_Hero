#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "3_App/Data_Transfer/Referee/referee_key_data.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
struct Botton_Press_Check
{
    Enum_press_status_e Press_Status;
    float Press_Time;
};

enum Enum_Lever_Status
{
    Lever_UP = 0,
    Lever_MID,
    Lever_DOWN,
    Lever_Event_NONE,
    Lever_Event_UP2MID,
    Lever_Event_MID2DOWN,
    Lever_Event_DOWN2MID,
    Lever_Event_MID2UP,
};

struct Remote_Control_Data_S
{
    int16_t Left_Joystick_X;    //左摇杆纵向
    int16_t Left_Joystick_Y;    //左摇杆横向
    int16_t Right_Joystick_X;   //右摇杆纵向
    int16_t Right_Joystick_Y;   //右摇杆横向
    int16_t SA;                 //拨轮SA
    int16_t SB;                 //拨轮SB
    int16_t SC;                 //拨轮SC
    int16_t SD;                 //拨轮SD
    int16_t Left_Botton;        //左按键
    int16_t Right_Botton;       //右按键
    int16_t Left_Knob;          //左旋钮
    int16_t Right_Knob;         //右旋钮
    int16_t Botton1;            //按键1
    int16_t Botton2;            //按键2
    int16_t Botton3;            //按键3
    int16_t Botton4;            //按键4

    Enum_Lever_Status Lever_SA_Status;         //拨轮SA状态
    Enum_Lever_Status Lever_SB_Status;         //拨轮SB状态
    Enum_Lever_Status Lever_SC_Status;         //拨轮SC状态
    Enum_Lever_Status Lever_SD_Status;         //拨轮SD状态


    bool Left_Botton_Status;                      //左按键按下标志位
    bool Left_Botton_Last_Status;                 //左按键上次状态
    Enum_Key_Status Left_Botton_Event;            //左按键触发事件

    bool Right_Botton_Status;                     //右按键按下标志位
    bool Right_Botton_Last_Status;                //右按键上次状态
    Botton_Press_Check Right_Botton_Press_Check;  //右按键触发事件

    bool Botton1_Status;                          //按键1按下标志位
    bool Botton1_Last_Status;                     //按键1上次状态
    Enum_Key_Status Botton1_Event;                //按键1触发事件

    bool Botton2_Status;                          //按键2按下标志位
    bool Botton2_Last_Status;                     //按键2上次状态
    Enum_Key_Status Botton2_Event;                //按键2触发事件

    bool Botton3_Status;                          //按键3按下标志位
    bool Botton3_Last_Status;                     //按键3上次状态
    Enum_Key_Status Botton3_Event;                //按键3触发事件

    bool Botton4_Status;                          //按键4按下标志位
    bool Botton4_Last_Status;                     //按键4上次状态
    Enum_Key_Status Botton4_Event;                //按键4触发事件


    Enum_press_status_e Right_Botton_Press_Status;         //右按键按下状态
};

class Class_RemoteControl
{
public:
    void Remote_Control_Data_Init(Remote_Control_Data_S* rc_Data);      //遥控器数据初始化

    void Remote_Control_Data_Update();                                  //遥控器数据更新

    static Enum_Lever_Status GetLeverStatus(int16_t value,int16_t last_value);                      //获取拨轮状态

    static Enum_Key_Status GetKeyEvent(bool now_status,bool last_status);                           //获取按键事件

    static Enum_press_status_e GetPressStatus(Botton_Press_Check* press_check,bool now_status);     //获取按键按下状态
private:
    Remote_Control_Data_S* RC_Data;
};


/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

