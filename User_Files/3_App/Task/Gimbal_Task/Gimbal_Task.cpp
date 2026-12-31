/**
 * @file Ammo_Task.cpp
 * @author Oyyp
 * @brief 发射模块控制任务
 * @version 0.1
 * @date 2026-09-16 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "Gimbal_Task.h"
// #include "2_Device/BSP/BMI088/bsp_bmi088.h"
// #include "2_Device/Plotter/Vofa/dvc_vofa.h"
// #include "2_Device/BSP/W25Q64JV/bsp_w25q64jv.h"
#include "1_Middleware/Driver/UART/drv_uart.h"
#include "2_Device/BSP/WS2812/bsp_ws2812.h"
// #include "2_Device/BSP/Buzzer/bsp_buzzer.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"
#include "1_Middleware/Driver/CRSF/crsf.h"
#include "2_Device/BSP/Power/bsp_power.h"
#include "2_Device/BSP/Key/bsp_key.h"
#include "1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h"
#include "1_Middleware/Algorithm/Matrix/alg_matrix.h"
#include "1_Middleware/Algorithm/SingWave/alg_sin.h"
#include "1_Middleware/Algorithm/SMC/alg_smc.h"
#include "1_Middleware/Algorithm/Slope/alg_slope.h"
#include "1_Middleware/Driver/WDG/drv_wdg.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "2_Device/Motor/Motor_DJI/drv_motor_dji.h"
#include "2_Device/Motor/Motor_DM/drv_motor_dm.h"
#include "2_Device/Motor/Motor_LK/drv_motor_lk.h"
#include "3_App/Task/Gimbal_Task/Dial/Dial_Control.h"
#include "3_App/Task/Gimbal_Task/Combination/combine.h"
#include <stdbool.h>
#include "Shoot/Shoot_Control.h"
#include "2_Device/IMU/HiPUNC/Hi12_MI1.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/
Class_Motor_DJI_C610 Motor_DJI_C610[2];
Class_Motor_DJI_C620 Motor_DJI_C620[3];
Class_Motor_DM_Normal Motor_DM_4340P;
Class_Motor_DM_Normal Motor_PitchJ1_8009P;
Class_Motor_DM_Normal Motor_PitchJ2_4340P;
// Class_Motor_DM_Normal Motor_DM_8009;

Combine_FSM Combine_Control;
Class_Dial Dial_Control;
Class_Shoot Shoot_Control;
Class_Slope Slope_J1_Angle;
float gyro_pitch= 0.0f;
float gyro_yaw= 0.0f;
float eul_pitch = 0.0f;
float eul_yaw = 0.0f;
float J1_testtorque = 0.0f;
float MG_testtorque = 0.0f;

/* Private variables ---------------------------------------------------------*/
    
// LED灯
int32_t red = 0;
int32_t green = 12;
int32_t blue = 12;
bool red_minus_flag = false;
bool green_minus_flag = false;
bool blue_minus_flag = true;

// 全局初始化完成标志位
extern "C"
{
    bool init_finished = false;
}

RAM_D2_BUFFER uint16_t test_count = 0;

float Sin_Out=0.0f;

float test_Target_Angle = 0.0f;

/* Private function declarations ---------------------------------------------*/


/* Function prototypes -------------------------------------------------------*/
/**
 * @brief CAN1回调函数
 *
 *
 */
void CAN1_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    switch (Header.Identifier)
    {
        case (0x201):
        {
            Motor_DJI_C620[0].CAN_RxCpltCallback();

            break;
        }
        case (0x202):
        {
            Motor_DJI_C620[1].CAN_RxCpltCallback();

            break;
        }
        case (0x203):
        {
            Motor_DJI_C620[2].CAN_RxCpltCallback();

            break;
        }
        case (0x22):
        {
            Motor_PitchJ1_8009P.CAN_RxCpltCallback();

            break;
        }
        default:
        {
            break;
        }
    }
}

void CAN2_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    switch (Header.Identifier)
    {
        // case (0x15):
        // {
        //     Motor_DM_8009.CAN_RxCpltCallback();

        //     break;
        // }
        case (0x16):
        {
            Motor_PitchJ2_4340P.CAN_RxCpltCallback();

            break;
        }
        case (0x201):
        {
            Motor_DJI_C610[0].CAN_RxCpltCallback();

            break;
        }
        case (0x202):
        {
            Motor_DJI_C610[1].CAN_RxCpltCallback();

            break;
        }
        default:
        {
            break;
        }
    }
}

void CAN3_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    if(Header.Identifier == G2C_commun.Return_Rx_ID())
    {
        G2C_commun.unpacked_data(Header);
    }
    if(Header.Identifier == 0x141)
    {
        Motor_Yaw_MG6010E.CAN_RxCpltCallback();
    }
    if(Header.Identifier == 0x20)
    {
        Motor_DM_4340P.CAN_RxCpltCallback();
    }
}

/**
 * @brief 每3600s调用一次
 *
 */
void Task3600s_Callback()
{
    SYS_Timestamp.TIM_3600s_PeriodElapsedCallback();
}

/**
 * @brief 每100ms调用一次
 *
 */
void Task100ms_Callback()
{
    Motor_DJI_C620[0].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_DJI_C620[1].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_DJI_C620[2].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_DJI_C610[0].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_DJI_C610[1].TIM_100ms_Alive_PeriodElapsedCallback();

    HI12_IMU.AliveCheck();
}

/**
 * @brief 每500ms调用一次
 * 
 */
void Task500ms_Callback()
{
    Tele_TIM_PeriodElapsedCallback();

    // static uint8_t j1_ticks = 0;
    // if (++j1_ticks == 20) // 20 × 500 ms = 10 s
    // {
    //     j1_ticks = 0;
        // if (J1_testtorque < 10.0f)
        // {
        //     const float next = J1_testtorque + 0.02f;
        //     J1_testtorque = next < 10.0f ? next : 10.0f;
        // }
        // if (J1_testtorque > 0.0f)
        // {
        //     const float next = J1_testtorque - 0.02f;
        //     J1_testtorque = next < 0.0f ? 0.0f : next;
        // }
    // }
}

/**
 * @brief 每1ms调用一次
 *
 */
void Task1ms_Callback()
{
    if(RC_Data_Transfer.Left_Botton_Event == PRESSED)
    {
        Shoot_Control.Set_Target_Motor_Omega(500.0f);
    }
    else
    {
        Shoot_Control.Set_Target_Motor_Omega(0.0f);
    }

    BSP_WS2812.Set_RGB(0, 0, 0);

    // 发送实例
    BSP_WS2812.TIM_10ms_Write_PeriodElapsedCallback();

    BSP_Key.TIM_1ms_Process_PeriodElapsedCallback();

    static int mod50 = 0;
    mod50++;
    if (mod50 == 50)
    {
        mod50 = 0;

        // 处理按键状态
        BSP_Key.TIM_50ms_Read_PeriodElapsedCallback();
    }
    static uint16_t mod100 = 0;

    mod100++;
    if (mod100 == 100)
    {
        mod100 = 0;

        Task100ms_Callback();
    }
    
    static uint16_t mod500 = 0;
    mod500++;
    if(mod500==500)
    {
        mod500=0;
        Task500ms_Callback();
    }

    // 喂狗
    TIM_1ms_IWDG_PeriodElapsedCallback();

    Wave_Output();
}

/**
 * @brief 初始化任务
 *
 */
void Task_Init()
{
    SYS_Timestamp.Init(&htim5);

    // USB初始化

    // WS2812的SPI
    SPI_Init(&hspi6, nullptr);

    // 电机的CAN
    CAN_Init(&hfdcan1, CAN1_Callback);
    CAN_Init(&hfdcan2, CAN2_Callback);
    // 云台与底盘板间通信
    CAN_Init(&hfdcan3, CAN3_Callback);

    //电机的初始化
    Motor_Init();

    //电源ADC的初始化
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    
    // flash的OSPI

    // 定时器中断初始化
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_Base_Start_IT(&htim7);

    // 串口空闲中断回调初始化
    UART_Init(&huart7, crsf_rx_idle_callback);

    //超核电子陀螺仪初始化
    HI12_IMU.Init(&huart10);
    
    // 初始化WS2812灯珠, 默认灯灭
    BSP_WS2812.Init(0, 0, 0);

    // BSP_Buzzer.Init();

    BSP_Power.Init();

    BSP_Key.Init();

    // BSP_BMI088.Init();

    BSP_Power.Set_Power(true, true, true);

    //低速斜坡测试
    Slope_J1_Angle.Init(0.000925f, 0.000925f, Slope_First_TARGET);

    //发射模块初始化
    // Shoot_Control.Shoot_Init(&Motor_DJI_C620[0],1.2f,0.05f,0.05f,Slope_First_REAL);

    Combine_Control.Combine_FSM_Init(&Motor_DJI_C610[2]);

    Shoot_Control.Shoot_Init(&Motor_DJI_C620[0],5.2f,0.001f,0.000001f,Slope_First_REAL);

    //拨盘模块初始化
    Dial_Control.Dial_Init(&Motor_DM_4340P,Shoot_Decision_Transfer.Fire_Signal_Init(),Shoot_Decision_Transfer.Enable_Signal_Init(),&Shoot_Control);

    // 标记初始化完成
    init_finished = true;
    
}

/**
 * @brief 前台循环任务
 *
 */
void Task_Loop()
{
    Namespace_SYS_Timestamp::Delay_Millisecond(1);
}

/**
 * @brief 电机初始化
 *
 */
void Motor_Init()
{
    Motor_DM_4340P.Init(&hfdcan3,0x20, 0x0A, Motor_DM_Control_Method_NORMAL_MIT_Position,12.5f,10.0f,28.0f,0.0f,0.0f,false);

    // Motor_DM_8009.Init(&hfdcan2,0x15, 0x05, Motor_DM_Control_Method_NORMAL_MIT_Omega,3.14f,20.0f,45.0f,0.0f,0.0f,true);

    Motor_Yaw_MG6010E.Init(&hfdcan3,Motor_LK_ID_0x141,MG,Motor_LK_Control_Method_ANGLE,0.0f,1.0f);
    Motor_Yaw_MG6010E.Feedforward_Cal.Init(0.5f,0.0f,0.02f,0.042f,0.065f,0.01f,0.0f,0.0f,0.0f);
    PID_Init(&Motor_Yaw_MG6010E.PID_Omega,5.28f,0.0f,0.0f,0.001f,0.98f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    PID_Init(&Motor_Yaw_MG6010E.PID_Angle,26.0f,0.0f,0.0f,0.001f,16.50f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);

    Motor_PitchJ1_8009P.Init(&hfdcan1,0x22, 0x0C, Motor_DM_Control_Method_NORMAL_MIT_Position,3.14f,45.0f,40.0f,0.0f,0.0f,false);

    Motor_PitchJ2_4340P.Init(&hfdcan2,0x16,0x06,Motor_DM_Control_Method_NORMAL_MIT_Position,3.14f,10.0f,28.0f,0.0f,0.0f,false);
    
    Motor_PitchJ1_8009P.Feedforward_Cal.Init(6.0f,0.0f,0.425f,0.0f,0.0f,0.0f,3.98f,-0.365f,3.98f);
    PID_Init(&Motor_PitchJ1_8009P.PID_Omega,15.0f,0.0f,0.0f,0.001f,4.375f,3.75f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    PID_Init(&Motor_PitchJ1_8009P.PID_Angle,10.0f,0.5f,0.0f,0.001f,15.0f,0.5f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    // Motor_DM_8009.SMC.Init(20.0f, 1.0f, 20.0f, 1.0f, 1.0f,0.000f,20.0f,0.0f,1.0f,1.5f,SMC_Control_Type_Position,Exponential_rate,Sign,None);

    // Motor_DM_8009.Feedforward_Cal.Init(2.0f, 0.0f, 0.225f, 0.2f, 0.1f, 0.05f, 0.0f, 0.0f, 0.0f);
    // PID_Init(&Motor_DM_8009.PID_Omega,20.0f,3.0f,0.0f,0.001f,5.0f,0.0f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    // PID_Init(&Motor_DM_8009.PID_Angle,10.0f,0.0f,0.0f,0.001f,0.00f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);

                                                                                     //0.6  -0.557
    Motor_PitchJ2_4340P.Feedforward_Cal.Init(2.8f, 0.0f, 0.425f, 0.0f, 0.0f, 0.01f, 0.6f, -0.557f, 0.6f);
    PID_Init(&Motor_PitchJ2_4340P.PID_Omega,28.0f,0.0f,0.0f,0.001f,2.625f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    PID_Init(&Motor_PitchJ2_4340P.PID_Angle,10.0f,0.0f,0.0f,0.001f,22.5f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    // Motor_PitchJ2_4340P.Feedforward_Cal.Init(6.0f, 0.0f, 0.95f, 0.0f, 0.0f, 0.01f, 3.146f, -0.0005f, 3.146f);
    // PID_Init(&Motor_PitchJ2_4340P.PID_Omega,,28.0f0.0f,0.0f,0.001f,4.25,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);
    // PID_Init(&Motor_PitchJ2_4340P.PID_Angle,5.0f,2.0f,0.0f,0.001f,12.5f,0.00f,0.00f,0.00f,0.0f,0.0f,0.0f,0.0f,None);

    Motor_PitchJ1_8009P.CAN_Send_Enter();

    // Motor_DM_8009.CAN_Send_Enter();
    
    Motor_PitchJ2_4340P.CAN_Send_Enter();

    Motor_DJI_C620[0].Init(&hfdcan1,Motor_DJI_ID_0x201,Motor_DJI_Control_Method_OMEGA_SMC,1.0f);
    Motor_DJI_C620[1].Init(&hfdcan1,Motor_DJI_ID_0x202,Motor_DJI_Control_Method_OMEGA_SMC,1.0f);
    Motor_DJI_C620[2].Init(&hfdcan1,Motor_DJI_ID_0x203,Motor_DJI_Control_Method_OMEGA_SMC,1.0f);

    Motor_DJI_C610[0].Init(&hfdcan2, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA, 36.0f);
    Motor_DJI_C610[1].Init(&hfdcan2, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA, 36.0f);
}


/**
 * @brief 电机定时器周期Elapsed回调函数
 * 
 */
void Motor_TIM_Calculate_PeriodElapsedCallback()
{
    Motor_DJI_C620[0].TIM_Calculate_PeriodElapsedCallback();
    Motor_DJI_C620[1].TIM_Calculate_PeriodElapsedCallback();
    Motor_DJI_C620[2].TIM_Calculate_PeriodElapsedCallback();
    Motor_DJI_C610[0].TIM_Calculate_PeriodElapsedCallback();
    Motor_DJI_C610[1].TIM_Calculate_PeriodElapsedCallback();
}

/**
 * @brief 波形输出
 * 
 */
void Wave_Output()
{
    // static int8_t press_count = -1;
    // if(BSP_Key.Get_Key_Status()== BSP_Key_Status_TRIG_PRESSED_FREE)
    // {
    //     press_count++;
    // }
    // if(press_count%2==1)
    if(RC_Data_Transfer.Left_Botton_Event == PRESSED)
    {
        // ALG_Sin_Generate(&Sin_Out, sin_outp, -6.28f, 1000.0f);
        // ALG_Value_Toggle_Periodic(&Sin_Out, 3.0f,-3.0f,10.0f,1000.0f);
        // ALG_Sin_Generate(&Sin_Out, 2.0f, -100.0f, 1000.0f);
        // ALG_Sin_Sweep_Generate(&Sin_Out, 0.1f, 50.0f, 0.415f,1.5f,1000.0f);
        // Motor_PitchJ2_4340P.Set_Feedforward_Torque(Motor_PitchJ2_4340P.Feedforward_Cal.Feedforward_Calculate(0.0f, Motor_PitchJ2_4340P.Get_Now_Omega(), eul_pitch));
        // ALG_Sin_Step_Sweep_Generate(&Sin_Out, k_sweep_table, K_SWEEP_TABLE_SIZE, 0.5f, 1000.0f);
        // Sin_Out += -((RC_Data_Transfer.Left_Joystick_Y / 820.0f)* 0.001875f);
        // Motor_Yaw_MG6010E.Set_Target_Angle(Sin_Out);
        // Motor_PitchJ1_8009P.Set_Target_Angle(Slope_J1_Angle.TIM_Calculate_GetOut(1.85f,Motor_PitchJ1_8009P.Get_Now_Angle()));
        // Motor_PitchJ2_4340P.Set_Target_Angle((RC_Data_Transfer.Left_Joystick_X/1640.0f)*0.7f);
        // Motor_PitchJ2_4340P.Set_Feedforward_Torque(Motor_PitchJ2_4340P.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_PitchJ2_4340P.Get_Target_Omega(),-eul_pitch));
        // if(Sin_Out <= 0.35f)
        // {
        //     Sin_Out = 0.35f;
        // }
        // else
        // {
        //     Sin_Out = Sin_Out * 0.8f;
        // }
        // Motor_PitchJ1_8009P.Set_Target_Angle(Sin_Out);
        // Motor_PitchJ2_4340P.Set_Target_Angle((Sin_Out));
        // Shoot_Control.Set_Target_Motor_Omega(250.0f);
        // Motor_DJI_C620[1].Set_Target_Torque(Sin_Out);
        // Motor_DJI_C620[1].Set_Target_Omega(Sin_Out);
        // Motor_DM_4340P.Set_Control_Torque(Sin_Out);
        // Motor_DM_8009.Set_Control_Torque(Sin_Out);
        // Motor_DM_8009.Set_Target_Omega(Sin_Out);

    }
    else
    {
        // Motor_Yaw_MG6010E.Set_Target_Angle(Sin_Out);
        // Motor_PitchJ1_8009P.Set_Target_Angle(Slope_J1_Angle.TIM_Calculate_GetOut(0.01f,Motor_PitchJ1_8009P.Get_Now_Angle()));
        // Motor_DM_8009.Set_Target_Angle(0.0f);
        // Motor_PitchJ2_4340P.Set_Feedforward_Torque(Motor_PitchJ2_4340P.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_PitchJ2_4340P.Get_Target_Omega(),-eul_pitch));
        // Motor_PitchJ2_4340P.Set_Target_Angle(0.0f);
        // Motor_DJI_C620[1].Set_Target_Torque(0.0f);
        // Motor_DM_8009.Set_Control_Torque(0.0f);
        // Shoot_Control.Set_Target_Motor_Omega(0.0f);
        // Motor_DM_6220[0].Set_Target_Angle(0.0f);
        // Motor_DM_4340P.Set_Control_Torque(0.0f);
        // Motor_DJI_C620[1].Set_Target_Omega(0.0f);
        // Motor_DM_4340P.Set_Target_Omega(0.0f);
        return;
    }
}

void Gimbal_Task_Init(void *argument)
{
    Task_Init();
    for(;;)
    {
        Task_Loop();
    }
}

void J1_8009pControl()
{
    static uint8_t cal2 = 1;
    cal2++;
    if (cal2 == 2)
    {
        cal2 = 0;
        Motor_PitchJ1_8009P.Set_Feedforward_Torque(Motor_PitchJ1_8009P.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_PitchJ1_8009P.Get_Target_Omega(),Motor_PitchJ1_8009P.Get_Now_Angle()));
        Motor_PitchJ1_8009P.TIM_Send_PeriodElapsedCallback();
    }
}

void J2_4340pControl()
{
    if(RC_Data_Transfer.Left_Botton_Event == PRESSED)
    {
        Motor_PitchJ2_4340P.Feedforward_Cal.Reset(6.0f, 0.0f, 0.95f, 0.0f, 0.0f, 0.01f, 3.146f, -0.0005f, 3.146f);
        Motor_PitchJ2_4340P.PID_Omega.PID_reset(&Motor_PitchJ2_4340P.PID_Omega,4.25f,0.00f,0.00f,0.00f);
        Motor_PitchJ2_4340P.PID_Angle.PID_reset(&Motor_PitchJ2_4340P.PID_Angle,12.5f,0.00f,0.00f,0.00f);
        Motor_PitchJ2_4340P.Set_Feedforward_Torque(Motor_PitchJ2_4340P.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_PitchJ2_4340P.Get_Target_Omega(),-eul_pitch));
        Motor_PitchJ2_4340P.TIM_IMU_Send_PeriodElapsedCallback(eul_pitch,gyro_pitch);
    }
    else
    {
        Motor_PitchJ2_4340P.Feedforward_Cal.Reset(2.8f, 0.0f, 0.425f, 0.0f, 0.0f, 0.01f, 0.6f, -0.557f, 0.6f);
        Motor_PitchJ2_4340P.PID_Omega.PID_reset(&Motor_PitchJ2_4340P.PID_Omega,2.625f,0.00f,0.00f,0.00f);
        Motor_PitchJ2_4340P.PID_Angle.PID_reset(&Motor_PitchJ2_4340P.PID_Angle,11.25f,0.00f,0.00f,0.00f);
        Motor_PitchJ2_4340P.Set_Feedforward_Torque(Motor_PitchJ2_4340P.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_PitchJ2_4340P.Get_Target_Omega(),-eul_pitch));
        Motor_PitchJ2_4340P.TIM_IMU_Send_PeriodElapsedCallback(eul_pitch,gyro_pitch);
    }
}

void Yaw_MG6010EControl(const float __NowTarget,const float __NowOmega)
{
    if(RC_Data_Transfer.Lever_SA_Status != Lever_DOWN)
    {
        Motor_Yaw_MG6010E.Set_Disableflag(true);
        Motor_Yaw_MG6010E.TIM_Calculate_WithParam_PeriodElapsedCallback(__NowTarget,__NowOmega);
    }
    else
    {
        Motor_Yaw_MG6010E.Set_Disableflag(false);
        test_Target_Angle += -((RC_Data_Transfer.Left_Joystick_Y / 820.0f)* 0.001875f);
        Motor_Yaw_MG6010E.Set_Target_Angle(test_Target_Angle);
        Motor_Yaw_MG6010E.Set_Feedforward_Torque(Motor_Yaw_MG6010E.Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_Yaw_MG6010E.Get_Target_Omega(),0.0f));
        Motor_Yaw_MG6010E.TIM_Calculate_WithParam_PeriodElapsedCallback(__NowTarget,__NowOmega);
    }

}

void Gimbal_Task_Func(void *argument)
{

    //初始化电机
    osDelay(2000);
    Dial_Control.Dial_Motor_Enable();
    for(;;)
    { 
        // Motor_DM_8009.Set_Target_Angle(test_Target_Angle);

        gyro_pitch = -HI12_IMU.GyrY() * BASIC_MATH_DEG_TO_RAD;

        gyro_yaw = HI12_IMU.GyrZ() * BASIC_MATH_DEG_TO_RAD;

        eul_pitch = -HI12_IMU.Roll() * BASIC_MATH_DEG_TO_RAD;

        eul_yaw = HI12_IMU.Yaw() * BASIC_MATH_DEG_TO_RAD;

        // Motor_Yaw_MG6010E.Set_Target_Torque(MG_testtorque);
        Yaw_MG6010EControl(eul_yaw,gyro_yaw);

        J1_8009pControl();

        J2_4340pControl();

        Dial_Control.Dial_FSM_Run();

        Dial_Control.Dial_Run();

        Dial_Control.Barrel_Heat_Update_100ms();

        Combine_Control.Combine_FSM_Run();

        //发射模块控制
        Shoot_Control.Shoot_TIM_Calculate_PeriodElapsedCallback();

        //电机pid输出计算
        Motor_TIM_Calculate_PeriodElapsedCallback();

        // CAN发送数据
        TIM_1ms_CAN_PeriodElapsedCallback();

        osDelay(1);
    }
}
