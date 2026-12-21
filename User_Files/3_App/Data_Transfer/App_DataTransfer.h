#pragma once

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "3_App/Task/Chassis_Task/Chassis_LiftControl/Chassis_LiftControl.h"
#include "3_App/Data_Transfer/B2B_communication/app_c2gcommun.h"
/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
extern Class_Chassis_LiftControl Class_LiftControl;
extern Class_B2B_Communication Class_C2G_Communication;
/* Exported function declarations --------------------------------------------*/

extern "C" void Robo_Dec_Fuc(void *argument);


