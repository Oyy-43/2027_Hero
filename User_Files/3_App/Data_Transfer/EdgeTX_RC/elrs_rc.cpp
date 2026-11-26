/**
 * @file elrs_rc.cpp
 * @author oyyp
 * @brief 解析常用的elrs通讯协议的控制信号和获取状态
 * @version 0.1
 * @date 2026-11-26 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "elrs_rc.h"
#include "1_Middleware/Driver/CRSF/crsf.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void Class_RemoteControl::Remote_Control_Data_Init(Remote_Control_Data_S* rc_Data)
{
    RC_Data = rc_Data;
    RC_Data->Left_Joystick_X = 0;
    RC_Data->Left_Joystick_Y = 0;
    RC_Data->Right_Joystick_X = 0;
    RC_Data->Right_Joystick_Y = 0;
    RC_Data->SA = 0;
    RC_Data->SB = 0;
    RC_Data->SC = 0;
    RC_Data->SD = 0;
    RC_Data->Left_Botton = 0;
    RC_Data->Right_Botton = 0;
    RC_Data->Left_Knob = 0;
    RC_Data->Right_Knob = 0;
    RC_Data->Botton1 = 0;
    RC_Data->Botton2 = 0;
    RC_Data->Botton3 = 0;
    RC_Data->Botton4 = 0;
    RC_Data->Lever_SA_Status = Lever_UP;
    RC_Data->Lever_SB_Status = Lever_UP;
    RC_Data->Lever_SC_Status = Lever_UP;
    RC_Data->Lever_SD_Status = Lever_UP;
    RC_Data->Left_Botton_Status = false;
    RC_Data->Left_Botton_Last_Status = false;
    RC_Data->Right_Botton_Status = false;
    RC_Data->Right_Botton_Last_Status = false;
    RC_Data->Right_Botton_Press_Check.Press_Status = Press_status_Free;
    RC_Data->Right_Botton_Press_Check.Press_Time = 0.0f;
    RC_Data->Botton1_Status = false;
    RC_Data->Botton1_Last_Status = false;
    RC_Data->Botton2_Status = false;
    RC_Data->Botton2_Last_Status = false;
    RC_Data->Botton3_Status = false;
    RC_Data->Botton3_Last_Status = false;
    RC_Data->Botton4_Status = false;
    RC_Data->Botton4_Last_Status = false;
    RC_Data->Left_Botton_Event = FREE;
    RC_Data->Botton1_Event = FREE;
    RC_Data->Botton2_Event = FREE;
    RC_Data->Botton3_Event = FREE;
    RC_Data->Botton4_Event = FREE;
    RC_Data->Right_Botton_Press_Status = Press_status_Free;
}

void Class_RemoteControl::Remote_Control_Data_Update()
{
    //读写之前保存上一次的值
    int16_t last_SA = RC_Data->SA;
    int16_t last_SB = RC_Data->SB;
    int16_t last_SC = RC_Data->SC;
    int16_t last_SD = RC_Data->SD;

    RC_Data->Left_Joystick_Y = rc_channels.ch[0];
    RC_Data->Left_Joystick_X = rc_channels.ch[1];
    RC_Data->Right_Joystick_X = rc_channels.ch[2];
    RC_Data->Right_Joystick_Y = rc_channels.ch[3];
    RC_Data->SA = rc_channels.ch[4];
    RC_Data->SB = rc_channels.ch[5];
    RC_Data->SC = rc_channels.ch[6];
    RC_Data->SD = rc_channels.ch[7];
    RC_Data->Left_Botton = rc_channels.ch[8];
    RC_Data->Right_Botton = rc_channels.ch[9];
    RC_Data->Left_Knob = rc_channels.ch[10];
    RC_Data->Right_Knob = rc_channels.ch[11];
    RC_Data->Botton1 = rc_channels.ch[12];
    RC_Data->Botton2 = rc_channels.ch[13];
    RC_Data->Botton3 = rc_channels.ch[14];
    RC_Data->Botton4 = rc_channels.ch[15];

    RC_Data->Lever_SA_Status = GetLeverStatus(RC_Data->SA, last_SA);
    RC_Data->Lever_SB_Status = GetLeverStatus(RC_Data->SB, last_SB);
    RC_Data->Lever_SC_Status = GetLeverStatus(RC_Data->SC, last_SC);
    RC_Data->Lever_SD_Status = GetLeverStatus(RC_Data->SD, last_SD);

    RC_Data->Left_Botton_Status = RC_Data->Left_Botton > 100;
    RC_Data->Right_Botton_Status = RC_Data->Right_Botton > 100;
    RC_Data->Botton1_Status = RC_Data->Botton1 > 100;
    RC_Data->Botton2_Status = RC_Data->Botton2 > 100;
    RC_Data->Botton3_Status = RC_Data->Botton3 > 100;
    RC_Data->Botton4_Status = RC_Data->Botton4 > 100;

    RC_Data->Left_Botton_Event = GetKeyEvent(RC_Data->Left_Botton_Status, RC_Data->Left_Botton_Last_Status);
    RC_Data->Right_Botton_Press_Status = GetPressStatus(&RC_Data->Right_Botton_Press_Check,
                                                        RC_Data->Right_Botton_Status);
    RC_Data->Botton1_Event = GetKeyEvent(RC_Data->Botton1_Status, RC_Data->Botton1_Last_Status);
    RC_Data->Botton2_Event = GetKeyEvent(RC_Data->Botton2_Status, RC_Data->Botton2_Last_Status);
    RC_Data->Botton3_Event = GetKeyEvent(RC_Data->Botton3_Status, RC_Data->Botton3_Last_Status);
    RC_Data->Botton4_Event = GetKeyEvent(RC_Data->Botton4_Status, RC_Data->Botton4_Last_Status);

    RC_Data->Left_Botton_Last_Status = RC_Data->Left_Botton_Status;
    RC_Data->Right_Botton_Last_Status = RC_Data->Right_Botton_Status;
    RC_Data->Botton1_Last_Status = RC_Data->Botton1_Status;
    RC_Data->Botton2_Last_Status = RC_Data->Botton2_Status;
    RC_Data->Botton3_Last_Status = RC_Data->Botton3_Status;
    RC_Data->Botton4_Last_Status = RC_Data->Botton4_Status;

}

Enum_Lever_Status Class_RemoteControl::GetLeverStatus(int16_t value,int16_t last_value)
{
    Enum_Lever_Status current_status;
    Enum_Lever_Status last_status;

    if(value < 0)
    {
        current_status = Lever_UP;
    }
    else if(value == 0)
    {
        current_status = Lever_MID;
    }
    else
    {
        current_status = Lever_DOWN;
    }

    if(last_value < 0)
    {
        last_status = Lever_UP;
    }
    else if(last_value == 0)
    {
        last_status = Lever_MID;
    }
    else
    {
        last_status = Lever_DOWN;
    }

    if(last_status == current_status)
    {
        return current_status;
    }

    if(last_status == Lever_UP && current_status == Lever_MID)
    {
        return Lever_Event_UP2MID;
    }
    if(last_status == Lever_MID && current_status == Lever_DOWN)
    {
        return Lever_Event_MID2DOWN;
    }
    if(last_status == Lever_DOWN && current_status == Lever_MID)
    {
        return Lever_Event_DOWN2MID;
    }
    if(last_status == Lever_MID && current_status == Lever_UP)
    {
        return Lever_Event_MID2UP;
    }

    return current_status;
}

Enum_Key_Status Class_RemoteControl::GetKeyEvent(bool now_status, bool last_status)
{
    if(now_status == last_status)
    {
        return now_status ? PRESSED : FREE;
    }

    return now_status ? TRIG_FREE_PRESSED : TRIG_PRESSED_FREE;
}

Enum_press_status_e Class_RemoteControl::GetPressStatus(Botton_Press_Check* press_check, bool now_status)
{
    if(now_status)
    {
        if(press_check->Press_Status != Press_status_Pressed &&
           press_check->Press_Status != Press_status_Hold)
        {
            press_check->Press_Time = SYS_Timestamp.Get_Now_Millisecond();
            press_check->Press_Status = Press_status_Pressed;
        }
        else if(SYS_Timestamp.Get_Now_Millisecond() - press_check->Press_Time >= 350.0f)
        {
            press_check->Press_Status = Press_status_Hold;
        }

        return press_check->Press_Status;
    }

    if(press_check->Press_Status == Press_status_Pressed)
    {
        press_check->Press_Status = (SYS_Timestamp.Get_Now_Millisecond() - press_check->Press_Time < 350.0f)
            ? Press_status_Click
            : Press_status_Free;
        return press_check->Press_Status;
    }

    press_check->Press_Status = Press_status_Free;
    return Press_status_Free;
}
/* Function prototypes -------------------------------------------------------*/

