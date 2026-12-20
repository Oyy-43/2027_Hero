#pragma once

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "3_App/Data_Transfer/Referee/referee.h"
#include "3_App/Data_Transfer/Referee/referee_key_data.h"
#include "3_App/Data_Transfer/EdgeTX_RC/elrs_rc.h"
#include "3_App/Data_Transfer/B2B_communication/app_g2ccommun.h"
#include "2_Device/Motor/Motor_LK/drv_motor_lk.h"
/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

class Shoot_Decision 
{
    public:

    inline bool* Fire_Signal_Init();           //给任务返回开火信号源

    inline bool* Enable_Signal_Init();         //给任务返回使能信号源

    void Fire_Signal_Decide();          //开火信号决策
    
    void Enable_Signal_Decide();        //使能信号决策

    private:

    bool Fire_Signal;                   //开火信号，仅在这个类中决策，被更改

    bool Enable_Signal;                 //使能信号
};

/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
extern Shoot_Decision Shoot_Decision_Transfer;
extern Remote_Control_Data_S RC_Data_Transfer;
extern referee_control_status_s Kb_Data;
extern Class_B2B_Communication G2C_commun;

extern Class_Motor_LK        Motor_Yaw_MG6010E;
/* Exported function declarations --------------------------------------------*/

inline bool* Shoot_Decision::Fire_Signal_Init()
{
    return &Fire_Signal;
}

inline bool* Shoot_Decision::Enable_Signal_Init()
{
    return &Enable_Signal;
}


extern "C" void Robo_Dec_Fuc(void *argument);


