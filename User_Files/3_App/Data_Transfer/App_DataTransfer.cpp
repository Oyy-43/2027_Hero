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
#include "3_App/Task/Chassis_Task/Chassis_LiftControl/Chassis_LiftControl.h"
#include "3_App/Data_Transfer/B2B_communication/app_c2gcommun.h"
#include "cmsis_os2.h"
#include "crsf.h"
/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/
Class_B2B_Communication Class_C2G_Communication;
Class_Chassis_LiftControl Class_LiftControl;
/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/**
 * @brief 机器人决策函数
 * @param void
 * @return void
 */
void Robo_Dec_Fuc(void *argument)
{
    Class_C2G_Communication.Init(Chassis_Board, &hfdcan3, 0x01, 0x11);
    for(;;)
    {   
        Class_LiftControl.Lift_Run();
        osDelay(1);
    }
}


/* Function prototypes -------------------------------------------------------*/