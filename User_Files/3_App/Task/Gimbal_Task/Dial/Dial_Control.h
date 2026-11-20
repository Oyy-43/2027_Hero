#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "2_Device/Motor/Motor_DM/drv_motor_dm.h"
#include "3_App/Task/Gimbal_Task/Shoot/Shoot_Control.h"

/* Exported macros -----------------------------------------------------------*/
#define Stuck_Torque 8.0f                   //堵转扭矩阈值
#define Barrel_Heat_Cooling 6.6f            //热量冷却每0.1s恢复6.6热量
#define Barrel_Heat_Max 250.0f              //热量最大值
/* Exported types ------------------------------------------------------------*/

/**
 * @brief 拨盘电机的状态
 * 
 */
enum Dial_Status
{
    Dial_Disenable = 0,          // 拨盘电机未使能
    Dial_Enable,                 // 拨盘电机使能
    Dial_Fireing,                // 拨盘电机正在发射
    Dial_Stuck_Checking,         // 拨盘电机卡住怀疑
    Dial_StuckReleasing,         // 拨盘电机卡住后释放
};

/**
 * @brief 拨盘电机触发的事件
 *
 */
enum Dial_Event
{
    Dial_Event_None = 0,               // 无事件
    Dial_Event_Enable,                 // 使能事件
    Dial_Event_Disenable,              // 失能事件
    Dial_Event_Fire,                   // 开火发射事件
    Dial_Event_FireDone,               // 开火发射完成事件
    Dial_Event_Stuck_Doubt,            // 卡住怀疑事件
    Dial_Event_Stuck_Confirm,          // 卡住确认事件
    Dial_Event_Cancel,                 // 卡住怀疑取消事件
    Dial_Event_StuckRealseDone,        // 卡住后释放完成事件
};

class Class_Dial
{
    public:
    ::Dial_Status Dial_Status;
    
    ::Dial_Event  Dial_Event;

    //初始化拨盘电机，绑定拨盘电机和开火信号源，记录初始化时间戳
    void Dial_Init (Class_Motor_DM_Normal *__Dial_Motor_Pointer,bool *__Fire_Signal,bool *__Enable_Signal,const Class_Shoot *__Shoot_Control_Pointer);
    
    void Dial_FSM_Run();                                           //状态机运行
    
    void Dial_Event_update();                                      //事件触发更新

    bool Dial_Stuck_Check();                                       //堵转检测函数
    
    inline void Dial_Motor_Disenable();                             //失能拨盘电机

    inline void Dial_Motor_Enable();                                //使能拨盘电机

    void Dial_Motor_ToZero();                                       //拨盘电机正向回零

    void Dial_Motor_Deal();                                         //正常处理拨盘电机

    void Dial_Run();                                               //发射运行任务

    void Barrel_Heat_Update_100ms();                                //更新射击热量,42mm大弹丸一发100热量，每0.1s恢复6.6热量
    //内部变量
    float State_time;                                               //单位：毫秒

    float Begin_Time;                                               //单位：毫秒

    float Current_Time;                                     
    private:

    const Class_Shoot* Shoot_Control_Pointer;                       //摩擦轮实例指针

    Class_Motor_DM_Normal* Dial_Motor_Pointer;                      //拨盘电机实例指针

    uint64_t State_Begin_Time_Us = 0;

    bool* Fire_Signal;                                              //开火信号源

    bool* Enable_Signal;                                            //使能信号源

    bool  ToZero_Signal = true;                                     //回零标志位 

    float ToZero_Sample_Angle = NAN;                                //回零时记录的一次角度, NAN表示未记录

    float Current_Target_Angle;                                     //当前目标角度值

    float Last_Target_Angle;                                        //上一次的目标角度值，用来堵弹时回到上一次目标值

    float Barrel_Heat = 0.0f;                                     //射击热量

};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/
inline void Class_Dial::Dial_Motor_Enable()
{
    Dial_Motor_Pointer->CAN_Send_Enter();
}
