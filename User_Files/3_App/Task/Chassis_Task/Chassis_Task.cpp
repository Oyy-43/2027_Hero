/**
 * @file Chassis_Task.cpp
 * @author Oyyp
 * @brief 下板底盘代码所使用的任务
 * @version 0.1
 * @date 2026-09-15 0.1 init
 *
 * @copyright Copyright
 *
 */

/* Includes ------------------------------------------------------------------*/
#include "Chassis_Task.h"

// #include "2_Device/BSP/BMI088/bsp_bmi088.h"
// #include "2_Device/Plotter/Vofa/dvc_vofa.h"
// #include "2_Device/BSP/W25Q64JV/bsp_w25q64jv.h"
#include "1_Middleware/Driver/UART/drv_uart.h"
#include "2_Device/BSP/WS2812/bsp_ws2812.h"
// #include "2_Device/BSP/Buzzer/bsp_buzzer.h"
#include "1_Middleware/Driver/CRSF/crsf.h"
#include "2_Device/BSP/Power/bsp_power.h"
#include "2_Device/BSP/Key/bsp_key.h"
#include "1_Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.h"
#include "1_Middleware/Algorithm/Matrix/alg_matrix.h"
#include "1_Middleware/Algorithm/SingWave/alg_sin.h"
#include "1_Middleware/Algorithm/Slope/alg_slope.h"
#include "1_Middleware/Driver/WDG/drv_wdg.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "2_Device/Motor/Motor_DJI/drv_motor_dji.h"
#include "2_Device/Motor/Motor_DM/drv_motor_dm.h"
#include "2_Device/IMU/DM_BMI088/imu_dm_bmi088.h"
#include <stdbool.h>
#include "steer_control.h"
#include "Chassis_PowerControl/Chassis_PowerControl.h"
#include "3_App/Data_Transfer/App_DataTransfer.h"
#include "3_App/Data_Transfer/B2B_communication/app_c2gcommun.h"
#include "1_Middleware/Algorithm/Basic/alg_basic.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/
Class_Motor_DJI_C620 Motor_C620[4];
Class_Motor_DM_Normal Motor_DM_6220[4];
Class_Motor_DM_Normal  Motor_DM_6216[3];

Steer_Chassis_Control Steer_Chassis;
Class_Chassis_PowerControl Chassis_PowerControl;
Class_Slope Slope_VX,Slope_VY,Slope_VW,Slope_F1,Slope_F2,Slope_B;
float cmd_vx,cmd_vy,cmd_vw;
float chassis_vx,chassis_vy,chassis_vw;
float test_angleL, test_angleR = 0.0f;
/* Private variables ---------------------------------------------------------*/

// LED灯
int32_t red = 0;
int32_t green = 12;
int32_t blue = 12;
bool red_minus_flag = false;
bool green_minus_flag = false;
bool blue_minus_flag = true;

// 全局初始化完成标志位
bool init_finished = false;

RAM_D2_BUFFER uint16_t test_count = 0;

RAM_D2_BUFFER float Sin_Out=0.0f;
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
        case (0x11):
        {
            Motor_DM_6220[0].CAN_RxCpltCallback();

            break;
        }
        case (0x12):
        {
            Motor_DM_6220[1].CAN_RxCpltCallback();

            break;
        }
        case (0x13):
        {
            Motor_DM_6220[2].CAN_RxCpltCallback();

            break;
        }
        case (0x14):
        {
            Motor_DM_6220[3].CAN_RxCpltCallback();

            break;
        }
    }
}

void CAN2_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    switch (Header.Identifier)
    {
        case (0x201):
        {
            Motor_C620[0].CAN_RxCpltCallback();

            break;
        }
        case (0x202):
        {
            Motor_C620[1].CAN_RxCpltCallback();

            break;
        }
        case (0x203):
        {
            Motor_C620[2].CAN_RxCpltCallback();

            break;
        }
        case (0x204):
        {
            Motor_C620[3].CAN_RxCpltCallback();

            break;
        }
        case (0x15):
        {
            Motor_DM_6216[0].CAN_RxCpltCallback();

            break;
        }
        case (0x16):
        {
            Motor_DM_6216[1].CAN_RxCpltCallback();

            break;
        }
        case (0x17):
        {
            Motor_DM_6216[2].CAN_RxCpltCallback();

            break;
        }
    }
}

void CAN3_Callback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer)
{
    switch (Header.Identifier)
    {
        case(0x01):
        {
            Class_C2G_Communication.unpacked_data(Buffer);

            break;
        }

        case(0x02):
        {
            Class_C2G_Communication.unpacked_data2(Buffer);

            break;
        }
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
 * @brief 每500ms调用一次
 * 
 */
void Task500ms_Callback()
{
    Tele_TIM_PeriodElapsedCallback();
}

/**
 * @brief 每100ms调用一次
 *
 */
void Task100ms_Callback()
{
    Motor_C620[0].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_C620[1].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_C620[2].TIM_100ms_Alive_PeriodElapsedCallback();
    Motor_C620[3].TIM_100ms_Alive_PeriodElapsedCallback();
}

/**
 * @brief 每1ms调用一次电机计算函数
 *
 */
void Task1ms_Chassis_Calculate_Callback()
{   
    Chassis_Control_Task();
}


/**
 * @brief 每1ms调用一次
 *
 */
void Task1ms_Callback()
{
    //底盘数据更新函数,1ms调用一次
    Task1ms_Chassis_Calculate_Callback();

    //请求DM_BMI088数据,1ms调用一次
    DM_BMI088.BMI_088_TIM1msCall_Send_Request();
    
    // dji电机的CAN发送函数, 2ms发送一次
    static int mod2 = 0;
    mod2++;
    if (mod2 == 2)
    {
        mod2 = 0;
        Motor_C620[0].TIM_Calculate_PeriodElapsedCallback();
        Motor_C620[1].TIM_Calculate_PeriodElapsedCallback();
        Motor_C620[2].TIM_Calculate_PeriodElapsedCallback();
        Motor_C620[3].TIM_Calculate_PeriodElapsedCallback();
    }
    TIM_1ms_CAN_PeriodElapsedCallback();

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
    CAN_Init(&hfdcan3, CAN3_Callback);

    //电源ADC的初始化
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    
    // flash的OSPI

    //电机滤波器初始化
    // Filter_Init_All();

    //斜波规划器初始化
    Slope_VX.Init(0.08f, 0.8f, Slope_First_REAL);
    Slope_VY.Init(0.08f, 0.8f, Slope_First_REAL);
    Slope_VW.Init(0.08f, 0.8f, Slope_First_REAL);
    Slope_F1.Init(0.0075f, 0.0075f, Slope_First_REAL);
    Slope_F2.Init(0.0075f, 0.0075f, Slope_First_REAL);
    Slope_B.Init(0.005f, 0.005f, Slope_First_TARGET);
    
    //电机初始化
    Motor_Init();

    //电机PID参数初始化
    PID_Init_All();
    // 定时器中断初始化
    HAL_TIM_Base_Start_IT(&htim5);
    HAL_TIM_Base_Start_IT(&htim7);

    // 串口空闲中断回调初始化
    UART_Init(&huart7, crsf_rx_idle_callback);
    UART_Init(&huart2, DM_BMI088_Idle_Callback);
    
    // 初始化WS2812灯珠, 默认灯灭
    BSP_WS2812.Init(0, 0, 0);

    // 陀螺仪的初始化
    DM_BMI088.BMI088_Init(&UART2_Manage_Object, 0x01);

    // BSP_Buzzer.Init();

    BSP_Power.Init();

    BSP_Key.Init();

    // BSP_BMI088.Init();

    BSP_Power.Set_Power(true, true, true);

    //底盘初始化
    Steer_Chassis.Init(6.0f, 0.1f, 0.4f, 0.4f,59.0f);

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
    Motor_C620[0].Init(&hfdcan2, Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA, 15.7647058f);
    Motor_C620[1].Init(&hfdcan2, Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA, 15.7647058f);
    Motor_C620[2].Init(&hfdcan2, Motor_DJI_ID_0x203, Motor_DJI_Control_Method_OMEGA, 15.7647058f);
    Motor_C620[3].Init(&hfdcan2, Motor_DJI_ID_0x204, Motor_DJI_Control_Method_OMEGA, 15.7647058f);

    Motor_DM_6216[0].Init(&hfdcan2, 0x15, 0x5, Motor_DM_Control_Method_NORMAL_MIT_Position,6.28319f,40.0f,70.0f,0.0f,0.0f,false);  //MAX:27,50
    Motor_DM_6216[1].Init(&hfdcan2, 0x16, 0x6, Motor_DM_Control_Method_NORMAL_MIT_Position,6.28319f,40.0f,70.0f,0.0f,0.0f,false);
    Motor_DM_6216[2].Init(&hfdcan2, 0x17, 0x7, Motor_DM_Control_Method_NORMAL_MIT_Position,6.28319f,40.0f,70.0f,0.0f,0.0f,false);

    Motor_DM_6220[0].Init(&hfdcan1, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT_Position,3.14159f,45.0f,10.0f);
    Motor_DM_6220[1].Init(&hfdcan1, 0x12, 0x02, Motor_DM_Control_Method_NORMAL_MIT_Position,3.14159f,45.0f,10.0f);
    Motor_DM_6220[2].Init(&hfdcan1, 0x13, 0x03, Motor_DM_Control_Method_NORMAL_MIT_Position,3.14159f,45.0f,10.0f);
    Motor_DM_6220[3].Init(&hfdcan1, 0x14, 0x04, Motor_DM_Control_Method_NORMAL_MIT_Position,3.14159f,45.0f,10.0f);

    Motor_DM_6220[0].CAN_Send_Enter();
    Motor_DM_6220[1].CAN_Send_Enter();
    Motor_DM_6220[2].CAN_Send_Enter();
    Motor_DM_6220[3].CAN_Send_Enter();
    Motor_DM_6216[0].CAN_Send_Enter();
    Motor_DM_6216[1].CAN_Send_Enter();
    Motor_DM_6216[2].CAN_Send_Enter();

}

/**
 * @brief 给整车的电机PID参数初始化
 * 
 */
void PID_Init_All()
{   
    Motor_C620[0].Feedforward_Cal.Init(0.5f, 0.0f, 0.047103f, 0.071482f, 0.5f,0.01f,0.0f,0.0f,0.0f);
    Motor_C620[1].Feedforward_Cal.Init(0.5f, 0.0f, 0.047103f, 0.071482f, 0.5f,0.01f,0.0f,0.0f,0.0f);
    Motor_C620[2].Feedforward_Cal.Init(0.5f, 0.0f, 0.047103f, 0.071482f, 0.5f,0.01f,0.0f,0.0f,0.0f);
    Motor_C620[3].Feedforward_Cal.Init(0.5f, 0.0f, 0.047103f, 0.071482f, 0.5f,0.01f,0.0f,0.0f,0.0f);

    //底盘轮向电机PID参数初始化                            //  0.175f 1.25 0.0 2.5f
    PID_Init(&Motor_C620[0].PID_Omega,6.0f ,0.0, 0.00, 0.002f,0.50f,0.00f,0.0f,0.0f,0,0,0,0,Integral_Limit);   //0.15
    PID_Init(&Motor_C620[1].PID_Omega,6.0f, 0.0, 0.00, 0.002f,0.50f,0.00f,0.0f,0.0f,0,0,0,0,Integral_Limit);
    PID_Init(&Motor_C620[2].PID_Omega,6.0f, 0.0, 0.00, 0.002f,0.50f,0.00f,0.0f,0.0f,0,0,0,0,Integral_Limit);
    PID_Init(&Motor_C620[3].PID_Omega,6.0f, 0.0, 0.00, 0.002f,0.50f,0.00f,0.0f,0.0f,0,0,0,0,Integral_Limit);

    //抬升电机的PID参数初始化
    PID_Init(&Motor_DM_6216[0].PID_Omega,12.0f, 2.5f, 0.00f, 0.002f,3.00f,7.50f,0.00f,0.00f,0.0f,0.0f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6216[1].PID_Omega,12.0f, 2.5f, 0.00f, 0.002f,3.00f,7.50f,0.00f,0.00f,0.0f,0.0f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6216[2].PID_Omega,12.0f, 2.5f, 0.00f, 0.002f,1.625f,4.75f,0.00f,0.0f,0.0f,0.0f,0,0,Integral_Limit);

    PID_Init(&Motor_DM_6216[0].PID_Angle,18.0f, 0.0f, 0.00f, 0.002f,10.00f,0.00f,0.00f,0.00f,0.0f,0.0f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6216[1].PID_Angle,18.0f, 0.0f, 0.00f, 0.002f,10.00f,0.00f,0.00f,0.00f,0.0f,0.0f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6216[2].PID_Angle,18.0f, 0.0f, 0.00f, 0.002f,30.00f,0.00f,0.00f,0.00f,0.0f,0.0f,0,0,Integral_Limit);

    //舵向电机速度环PID参数初始化
    PID_Init(&Motor_DM_6220[0].PID_Omega,2.7f, 0.65f, 0.00f, 0.001f,0.0175f,2.055f,0.0f,0.00f,2.0f,0.5f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6220[1].PID_Omega,2.7f, 0.65f, 0.00f, 0.001f,0.0175f,2.055f,0.0f,0.00f,2.0f,0.5f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6220[2].PID_Omega,2.7f, 0.65f, 0.00f, 0.001f,0.0175f,2.055f,0.0f,0.00f,2.0f,0.5f,0,0,Integral_Limit);
    PID_Init(&Motor_DM_6220[3].PID_Omega,2.7f, 0.65f, 0.00f, 0.001f,0.0175f,2.055f,0.0f,0.00f,2.0f,0.5f,0,0,Integral_Limit);
    // PID_Init(&Motor_DM_6220[0].PID_Omega,2.7f, 0.7f, 0.00f, 0.001f,0.025f,0.35f,0.0f,0.025f,2.0f,0.5f,0,0,Integral_Limit);

    //舵向电机角度环PID参数初始化
    PID_Init(&Motor_DM_6220[0].PID_Angle,30.0f, 5.0f, 0.0f, 0.001f,28.0f,0.0f,1.65f,50.0f,0.0f,0.0f,0,0.0f,Integral_Limit|Derivative_On_Measurement);
    PID_Init(&Motor_DM_6220[1].PID_Angle,30.0f, 0.0f, 0.0f, 0.001f,28.0f,0.0f,1.65f,50.0f,0.0f,0.0f,0,0.0f,Integral_Limit|Derivative_On_Measurement);    
    PID_Init(&Motor_DM_6220[2].PID_Angle,30.0f, 5.0f, 0.0f, 0.001f,28.0f,0.0f,1.65f,50.0f,0.0f,0.0f,0,0.0f,Integral_Limit|Derivative_On_Measurement);
    PID_Init(&Motor_DM_6220[3].PID_Angle,30.0f, 5.0f, 0.0f, 0.001f,28.0f,0.0f,1.65f,50.0f,0.0f,0.0f,0,0.0f,Integral_Limit|Derivative_On_Measurement);
}

/**1
 * @brief 给整车的电机滤波器初始化
 * 
 */
void Filter_Init_All()
{
    //底盘轮向电机滤波器初始化
    for(int i =0;i<4;i++){
        Motor_C620[i].Filter_Omega.Init(0.0f,0.0f,Filter_Frequency_Type_LOWPASS,50.0f,0.0f,1000.0f);
    }
    for(int i =0;i<4;i++){
        Motor_DM_6220[i].Filter_Omega.Init(0.0f,0.0f,Filter_Frequency_Type_LOWPASS,40.0f,0.0f,1000.0f);
    }
}

/**
 * @brief 波形输出
 * 
 */
void Wave_Output()
{
    static int8_t press_count = -1;
    if(BSP_Key.Get_Key_Status()== BSP_Key_Status_TRIG_PRESSED_FREE)
    {
        press_count++;
    }
     if(press_count%2==1)
     {
        ALG_Sin_Generate(&Sin_Out, 1.5f, 1.0f,1000.0f);
        // ALG_Sin_Sweep_Generate(&Sin_Out, 0.1f, 50.0f, 1.66f,1.8f,1000.0f);
        // Motor_DM_6220[0].Set_Target_Angle(Sin_Out);
        // ALG_Value_Toggle_Periodic(&Sin_Out, 3.8f,0.0f,3.0f,1000.0f);
        // ALG_Sin_Step_Sweep_Generate(&Sin_Out, k_sweep_table, K_SWEEP_TABLE_SIZE, 0.5f, 1000.0f);
        // Motor_DM_6216[2].Set_Target_Omega(Sin_Out);
        chassis_vw = Sin_Out;
        // Motor_C620[1].Set_Target_Omega(Sin_Out);
        // Motor_DM_6216[2].Set_Control_Torque(Sin_Out+Motor_DM_6216[2].Constant_Feedforward_Torque);        
        // cmd_vy = Sin_Out;
     }
    else
    {
        // cmd_vy = 0.0f;
        // Motor_DM_6216[2].Set_Target_Angle(0.0f);
        chassis_vw = 0.0f;
        // Motor_C620[1].Set_Target_Omega(0.0f);
        // Motor_DM_6220[2].Set_Target_Angle(0.0f);
        // Motor_DM_6216[2].Set_Target_Omega(0.0f);
        // Motor_DM_6216[2].Set_Control_Torque(0.0f+Motor_DM_6216[2].Constant_Feedforward_Torque);     
        // Motor_DM_6220[1].Set_Target_Angle(0.0f);
    }
}

void Chassis_Control_Task()
{
    cmd_vx = Slope_VX.TIM_Calculate_GetOut((Class_C2G_Communication.Return_Right_Joystick_X()/820.0f),Steer_Chassis.Get_Chassis_Now_Velocity_X());
    cmd_vy = Slope_VY.TIM_Calculate_GetOut((-Class_C2G_Communication.Return_Right_Joystick_Y()/820.0f),Steer_Chassis.Get_Chassis_Now_Velocity_Y());
    cmd_vw = Slope_VW.TIM_Calculate_GetOut((-Class_C2G_Communication.Return_Left_Knob()/820.0f),Steer_Chassis.Get_Chassis_Now_Velocity_W());

    const float yaw_angle = Basic_Math_Modulus_Normalization(Class_C2G_Communication.Return_Yaw_Angle(), 2.0f * PI);
    const float cos_yaw = arm_cos_f32(yaw_angle);
    const float sin_yaw = arm_sin_f32(yaw_angle);
    chassis_vx = cos_yaw * cmd_vx - sin_yaw * cmd_vy;
    chassis_vy = sin_yaw * cmd_vx + cos_yaw * cmd_vy;



    Steer_Chassis.Set_Chassis_Control_Mode(Class_C2G_Communication.Return_Chassis_TargetMode());
    // Steer_Chassis.Set_Chassis_Control_Mode(Chassis_Control_Mode_Normal);

    switch (Steer_Chassis.Get_Chassis_Control_Mode())
    {
        case Chassis_Control_Mode_Stop:
        {
            Steer_Chassis.Set_Target_Velocity(0.0f,0.0f,0.0f);
            break;
        }
        case Chassis_Control_Mode_Normal:
        {
            Steer_Chassis.Set_Target_Velocity(chassis_vx,chassis_vy,cmd_vw);
            break;
        }
        case Chassis_Control_Mode_Follow:
        {
            chassis_vw = PID_Calculate(&Steer_Chassis.PID_Follow, Class_C2G_Communication.Return_Yaw_Angle(),0.0f);
            Steer_Chassis.Set_Target_Velocity(chassis_vx, chassis_vy,cmd_vw+chassis_vw);
            break;
        }
        case Chassis_Control_Mode_Gyring:
        {
            chassis_vw =Slope_VW.TIM_Calculate_GetOut(0.0f,Steer_Chassis.Get_Chassis_Now_Velocity_W());
            Steer_Chassis.Set_Target_Velocity(chassis_vx, chassis_vy,cmd_vw+chassis_vw);
            break;
        }
        default:
            Steer_Chassis.Set_Target_Velocity(0.0f, 0.0f, 0.0f);
            break;
    }

    Steer_Chassis.Set_Target_Velocity(chassis_vx, chassis_vy, cmd_vw+chassis_vw);

    Steer_Chassis.TIM_Calculate_PeriodElapsedCallback(Motor_C620[0].Get_Now_Omega(),Motor_C620[1].Get_Now_Omega(),-Motor_C620[2].Get_Now_Omega(),
    -Motor_C620[3].Get_Now_Omega(),Motor_DM_6220[0].Get_Now_Angle(),Motor_DM_6220[1].Get_Now_Angle(),Motor_DM_6220[2].Get_Now_Angle(),Motor_DM_6220[3].Get_Now_Angle());

    Motor_C620[0].Set_Target_Torque(Steer_Chassis.Get_Motor_Target_Torque()[0]);
    Motor_C620[1].Set_Target_Torque(Steer_Chassis.Get_Motor_Target_Torque()[1]);
    Motor_C620[2].Set_Target_Torque(-Steer_Chassis.Get_Motor_Target_Torque()[2]);
    Motor_C620[3].Set_Target_Torque(-Steer_Chassis.Get_Motor_Target_Torque()[3]);

    Motor_C620[0].Set_Target_Omega(Steer_Chassis.Get_Motor_Target_Omega()[0]);
    Motor_C620[1].Set_Target_Omega(Steer_Chassis.Get_Motor_Target_Omega()[1]);
    Motor_C620[2].Set_Target_Omega(-Steer_Chassis.Get_Motor_Target_Omega()[2]);
    Motor_C620[3].Set_Target_Omega(-Steer_Chassis.Get_Motor_Target_Omega()[3]);

    Motor_C620[0].Set_Feedforward_Torque(Motor_C620[0].Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_C620[0].Get_Target_Omega(),0.0f));
    Motor_C620[1].Set_Feedforward_Torque(Motor_C620[1].Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_C620[1].Get_Target_Omega(),0.0f));
    Motor_C620[2].Set_Feedforward_Torque(Motor_C620[2].Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_C620[2].Get_Target_Omega(),0.0f));
    Motor_C620[3].Set_Feedforward_Torque(Motor_C620[3].Feedforward_Cal.Feedforward_Calculate(0.0f,Motor_C620[3].Get_Target_Omega(),0.0f));

    //舵轮的坐标系其实和底盘的坐标系Z轴是相反的，所以这里要取负号
    Motor_DM_6220[0].Set_Target_Angle(-Steer_Chassis.Get_Steer_Target_Angle()[0]);
    Motor_DM_6220[1].Set_Target_Angle(-Steer_Chassis.Get_Steer_Target_Angle()[1]);
    Motor_DM_6220[2].Set_Target_Angle(-Steer_Chassis.Get_Steer_Target_Angle()[2]);
    Motor_DM_6220[3].Set_Target_Angle(-Steer_Chassis.Get_Steer_Target_Angle()[3]);
}

void Motor_6220SendMessage(void)
{
    Motor_DM_6220[0].TIM_Send_PeriodElapsedCallback();
    Motor_DM_6220[1].TIM_Send_PeriodElapsedCallback();
    Motor_DM_6220[2].TIM_Send_PeriodElapsedCallback();
    Motor_DM_6220[3].TIM_Send_PeriodElapsedCallback();
}

void Motor_6216SendMessage(void)
{   
    Motor_DM_6216[0].Set_Target_Angle(Slope_F1.TIM_Calculate_GetOut(Motor_DM_6216[0].Get_Slope_Target_Angle(),Motor_DM_6216[0].Get_Now_Angle()));
    Motor_DM_6216[1].Set_Target_Angle(Slope_F2.TIM_Calculate_GetOut(Motor_DM_6216[1].Get_Slope_Target_Angle(),Motor_DM_6216[1].Get_Now_Angle()));
    Motor_DM_6216[2].Set_Target_Angle(Slope_B.TIM_Calculate_GetOut(Motor_DM_6216[2].Get_Slope_Target_Angle(),Motor_DM_6216[2].Get_Now_Angle()));
    Motor_DM_6216[0].TIM_Send_PeriodElapsedCallback();
    Motor_DM_6216[1].TIM_Send_PeriodElapsedCallback();
    Motor_DM_6216[2].TIM_Send_PeriodElapsedCallback();
}

void Chassis_Task_Func(void *argument)
{
    osDelay(1000);
    //初始化电机
    Motor_Init();
    for(;;)
    {
        Motor_6220SendMessage();
        static uint16_t mod2 = 0;
        mod2++;
        if(mod2==2)
        {
            mod2=0;
            Motor_6216SendMessage();
        }
        osDelay(1);
    }
}


