#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "1_Middleware/System/Timestamp/sys_timestamp.h"
#include "3_App/Task/Chassis_Task/Chassis_Task.h"
#include "1_Middleware/Algorithm/Filter/Low_Pass_Filter/alg_Low_Pass.h"

/* Exported macros -----------------------------------------------------------*/
#define Position_threshold 0.1f         //角度到位检测阈值
#define Torque_Check_Threshold 0.5f     //扭矩检查阈值
#define Lift_Angle -1.516f               //每个电机的收回角度
#define Front_Down_Angle 0.5f          //下台阶的时候的前腿角度
#define Back_Down_Angle -1.0f            //下台阶的时候的后腿角度

/* Exported types ------------------------------------------------------------*/
enum ChassisLift_MotorEnum
{
    Chassis_lift_motor_FrontLeft = 0,
    Chassis_lift_motor_FrontRight,
    Chassis_lift_motor_BackLeft,
    Chassis_lift_motor_BackRight,
};


enum ChassisLift_Status
{
    Chassis_status_IDLE = 0,           //默认状态，底盘腿部电机不输出力矩
    Chassis_status_Prone,              //趴伏状态，底盘趴伏
    Chassis_status_Proning,            //趴伏状态中，等待趴伏完成
    Chassis_status_StandUping,         //站立状态中
    Chassis_status_StandUp,            //站立成功完毕
    Chassis_status_Checking,           //检查状态，锁住舵向角度为0，检查前腿是否超过阻力扭矩阈值
    Chassis_status_Frontlifting,       //已检查到了扭矩超过阈值，前腿正在往后摆
    Chassis_status_FrontliftDone,      //前腿后摆完成,这个状态中检查后腿的扭矩是否超过阈值
    Chassis_status_Backlifting,        //后腿扭矩检测超过阈值，后腿正在往前摆
    Chassis_status_DownChanging,       //切换成下台阶状态，前腿前转一点，后退后转一点，切换中
    Chassis_status_DownDone,           //切换下台阶状态完成，整个底盘准备下台阶
};

enum ChassisLift_Event
{
    Chassis_event_NONE = 0,
    Chassis_event_StandUp,             //全腿抬升
    Chassis_event_StandUpdone,         //全腿抬升完毕
    Chassis_event_Check,               //进入检查扭矩阈值状态
    Chassis_event_FrontOvertorque,     //前腿扭矩超过阈值
    Chassis_event_Frontliftdone,       //前腿后摆完成
    Chassis_event_BackOvertorque,      //后腿扭矩超过阈值
    Chassis_event_Backliftdone,        //后腿后摆完成
    Chassis_event_DownChange,          //切换下台阶状态
    Chassis_event_DownChangedone,      //切换下台阶状态完成
    Chassis_event_Back_Reset,          //复位，强行进入趴伏状态
};

struct Chassis_LiftFsmStatus
{
    ChassisLift_Status Status;
    ChassisLift_Event Event;
    uint64_t State_time;
    uint64_t Begin_time;
    uint64_t Current_time;
};

class Class_Chassis_LiftControl
{
public:
    Chassis_LiftFsmStatus FsmStatus;

    void Lift_Init();

    void Lift_Run();

    void Lift_Event_Update();

    float Get_Chassis_Pitch_Err();

    bool Lift_Position_Check(ChassisLift_MotorEnum __Motor_Enum);

    bool Chassis_Pitch_Stable_Check();

private:

};

/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

