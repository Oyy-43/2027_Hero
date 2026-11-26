/**
 * @file referee_key_data.cpp
 * @author oyyp
 * @brief description
 * @version 0.1
 * @date 2026-11-24 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "referee_key_data.h"


/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

Referee_VTM_link Referee_VTM_link_Transfer;
/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/
void referee_VTM_data::Init(UART_HandleTypeDef *huart,E_VTM_version __VTM_version,referee_control_status_s* __Kb_Data)
{
    Referee_VTM_link_Transfer.Init(huart,__VTM_version);
    VTM_version = Referee_VTM_link_Transfer.Get_VTM_version();
    VT12_KM_data = Referee_VTM_link_Transfer.Get_VT12_keyboard_mouse_data();
    Kb_Data = __Kb_Data;
}

/**
 * @brief 获取裁判系统VT12键鼠数据
 * @param void
 * @return VTM_VT12_keyboard_mouse_data_t*
 */
void referee_VTM_data::Get_Referee_VTM12_data()
{
    //鼠标移动速度信息
    Kb_Data->mouse_x = VT12_KM_data->mouse_x/660 *10.0f;
    Kb_Data->mouse_y = VT12_KM_data->mouse_y/660 *10.0f;
    Kb_Data->mouse_z = VT12_KM_data->mouse_z/660 *10.0f;

    //鼠标左右键状态信息
    Kb_Data->mouse_left_key_status = VT12_KM_data->left_button_down? Press: Free;
    Kb_Data->mouse_right_key_status = VT12_KM_data->right_button_down? Press: Free;

    //键盘按键状态信息
    for(int i = 0;i<16;i++)
    {
        bool key_pressed = (VT12_KM_data->keyboard_value >> i) & 0x01;
        Kb_Data->key_board_status[0][i] = key_pressed? Press: Free;
    }

    //键盘组合键状态更新
    for(int i = 0;i < 16;i++)
    {
        if(i == 4 || i == 5)
        {
            continue; //跳过Shift和Ctrl键
        }

        Kb_Data->key_board_status[1][i] = Kb_Data->key_board_status[0][i] && Kb_Data->key_board_status[0][4]; //Shift组合键
        Kb_Data->key_board_status[2][i] = Kb_Data->key_board_status[0][i] && Kb_Data->key_board_status[0][5]; //Ctrl组合键

    }
}

/**
 * @brief 更新裁判系统VT12键鼠事件数据
 * @param void
 * @return void
 */
void referee_VTM_data::Referee_VTM12_data_update()
{
    /*------------------------------鼠标左键事件检测--------------------------------------*/
   switch (Kb_Data->mouse_last_left_key_status)   
   {

   case Free: //上次为未按下
       switch (Kb_Data->mouse_left_key_status)
         {

           case Free: //当前为未按下
               Kb_Data->mouse_left_key_event = FREE;
               break;
           
           case Press: //当前为按下
               Kb_Data->mouse_left_key_event = TRIG_FREE_PRESSED;
               break;

           default:
               break;
         }
        break;
   
   case Press: //上次为按下
       switch (Kb_Data->mouse_left_key_status)
         {

           case Free: //当前为未按下
               Kb_Data->mouse_left_key_event = TRIG_PRESSED_FREE;
               break;
           
           case Press: //当前为按下
               Kb_Data->mouse_left_key_event = PRESSED;
               break;

           default:
               break;
         }
        break;
    default:
        break;
   }
    /*------------------------------鼠标右键事件检测--------------------------------------*/   
    switch (Kb_Data->mouse_last_right_key_status)
    {
    case Free: //上次为未按下
         switch (Kb_Data->mouse_right_key_status)
         {
    
            case Free: //当前为未按下
                Kb_Data->mouse_right_key_event = FREE;
                break;
              
            case Press: //当前为按下
                Kb_Data->mouse_right_key_event = TRIG_FREE_PRESSED;
                break;

            default:
                break;
         }
        break;
    case Press: //上次为按下
         switch (Kb_Data->mouse_right_key_status)
         {
    
            case Free: //当前为未按下
                Kb_Data->mouse_right_key_event = TRIG_PRESSED_FREE;
                break;
              
            case Press: //当前为按下
                Kb_Data->mouse_right_key_event = PRESSED;
                break;

            default:
                break;
         }
        break;
    default:
        break;
    }
   /*------------------------------键盘按键事件检测--------------------------------------*/
   for (int i = 0; i < 16; i++)
   {
       switch (Kb_Data->key_board_last_status[0][i])
       {
       case Free: //上次为未按下
           switch (Kb_Data->key_board_status[0][i])
           {

               case Free: //当前为未按下
                   Kb_Data->key_board_event[0][i] = FREE;
                   break;
               
               case Press: //当前为按下
                   Kb_Data->key_board_event[0][i] = TRIG_FREE_PRESSED;
                   break;

               default:
                   break;
           }
           break;

       case Press: //上次为按下
           switch (Kb_Data->key_board_status[0][i])
           {

               case Free: //当前为未按下
                   Kb_Data->key_board_event[0][i] = TRIG_PRESSED_FREE;
                   break;
               
               case Press: //当前为按下
                   Kb_Data->key_board_event[0][i] = PRESSED;
                   break;

               default:
                   break;
           }
           break;
       }
   }
   /*------------------------------键盘组合键事件检测--------------------------------------*/
   for (size_t j = 1; j <= 2; j++)
   {
       for (int i = 0; i < 16; i++)
       {

           if (i == 4 || i == 5)   //跳过Shift和Ctrl键
           {
               continue;
           }

           switch (Kb_Data->key_board_last_status[j][i])
           {

           case Free: //上次为未按下
               switch (Kb_Data->key_board_status[j][i])
               {

                   case Free: //当前为未按下
                       Kb_Data->key_board_event[j][i] = FREE;
                       break;
                   
                   case Press: //当前为按下
                       Kb_Data->key_board_event[j][i] = TRIG_FREE_PRESSED;
                       break;

                   default:
                       break;
               }
               break;


           case Press: //上次为按下
               switch (Kb_Data->key_board_status[j][i])
               {

                   case Free: //当前为未按下
                       Kb_Data->key_board_event[j][i] = TRIG_PRESSED_FREE;
                       break;
                   
                   case Press: //当前为按下
                       Kb_Data->key_board_event[j][i] = PRESSED;
                       break;
                   
                   default:
                       break;
               }
            break;
           }
       }
   }      
   /*------------------------------键盘按键事件计数--------------------------------------*/

   for (uint16_t i = 0; i < 16; i++)
   {
       if (i == 4 || i == 5)   //跳过Shift和Ctrl键
       {
           continue;
       }

       if ((Kb_Data->key_board_event[0][i] == TRIG_FREE_PRESSED) && (Kb_Data->key_board_event[0][4] == FREE) && (Kb_Data->key_board_event[0][5] == FREE))
       {
           Kb_Data->key_count[0][i] ++;
       }
       if ((Kb_Data->key_board_event[1][i] == TRIG_FREE_PRESSED) && (Kb_Data->key_board_event[0][5] == FREE)) //Shift组合键
       {
           Kb_Data->key_count[1][i] ++;
       }
       if ((Kb_Data->key_board_event[2][i] == TRIG_FREE_PRESSED) && (Kb_Data->key_board_event[0][4] == FREE))   //Ctrl组合键
       {
           Kb_Data->key_count[2][i] ++;
       }
   }

   /*------------------------------获取上次检测状态--------------------------------------*/   
   //更新鼠标左键上次状态
   Kb_Data->mouse_last_left_key_status = Kb_Data->mouse_left_key_status;

   //更新鼠标右键上次状态
   Kb_Data->mouse_last_right_key_status = Kb_Data->mouse_right_key_status;

   //更新键盘按键上次状态
   for (size_t j = 0; j < 3; j++)
   {
       for (size_t i = 0; i < 16; i++)
       {
           Kb_Data->key_board_last_status[j][i] = Kb_Data->key_board_status[j][i];
       }
   }   
}

void referee_VTM_data::VTM_link_Data_update()
{
    switch (VTM_version)
    {
    case VT12:
        Get_Referee_VTM12_data();
        Referee_VTM12_data_update();
        break;
    default:
        break;
    }
}
/* Function prototypes -------------------------------------------------------*/

