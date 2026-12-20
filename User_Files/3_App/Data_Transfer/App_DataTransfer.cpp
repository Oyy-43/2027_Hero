/**
 * @file App_DataTransfer.cpp
 * @author Oyyp(2577468184@qq.com)
 * @brief 通过该文件实现各模块之间的数据传输，从而减少模块之间的耦合性，降低模块之间的依赖性
 * @version 0.1
 * @date 2026-09-18 0.1 init
 *
 * @copyright Copyright HUNAU-Robot(c) 2026
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "App_DataTransfer.h"
#include <stdint.h>
#include "stdio.h"
#include "2_Device/BSP/Key/bsp_key.h"
#include "cmsis_os2.h"
#include "crsf.h"
#include "2_Device/Motor/Motor_LK/drv_motor_lk.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/
Class_B2B_Communication G2C_commun;                     //云台板间通讯类
referee_control_status_s Kb_Data;                       //键盘系统图传链路键盘数据结构体
Shoot_Decision Shoot_Decision_Transfer;                 //开火信号决策类
referee_VTM_data Referee_VTM_data_Transfer;             //裁判系统图传链路数据类
Remote_Control_Data_S RC_Data_Transfer;                 //遥控器数据结构体
Class_RemoteControl Remote_Control_Transfer;            //遥控器数据类
/* Private variables ---------------------------------------------------------*/
Class_Motor_LK        Motor_Yaw_MG6010E;


/* Private function declarations ---------------------------------------------*/
/**
 * @brief 开火信号决策函数
 * @param void
 * @return void
 */
void Shoot_Decision::Fire_Signal_Decide()
{
    if(RC_Data_Transfer.Right_Botton_Press_Status == Press_status_Click)
    {
        Fire_Signal = true;
    }
    if(RC_Data_Transfer.Lever_SA_Status == Lever_DOWN)
    {
        Enable_Signal = true;
    }
    else
    {
        Enable_Signal = false;
    }
    return;
}

/**
 * @brief 机器人决策函数
 * @param void
 * @return void
 */
void Robo_Dec_Fuc(void *argument)
{
    G2C_commun.Init(Gimbal_Board,&hfdcan3,0x11,0x01);
    Remote_Control_Transfer.Remote_Control_Data_Init(&RC_Data_Transfer);
    Referee_VTM_data_Transfer.Init(&huart1,VT12,&Kb_Data);
    for(;;)
    {   
        Referee_VTM_data_Transfer.VTM_link_Data_update();
        Remote_Control_Transfer.Remote_Control_Data_Update();
        Shoot_Decision_Transfer.Fire_Signal_Decide();
        G2C_commun.send_data();
        osDelay(1);
    }
}


/* Function prototypes -------------------------------------------------------*/