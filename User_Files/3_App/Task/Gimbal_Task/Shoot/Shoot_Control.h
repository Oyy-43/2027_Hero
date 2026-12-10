#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "2_Device/Motor/Motor_DJI/drv_motor_dji.h"
#include "1_Middleware/Algorithm/Slope/alg_slope.h"

/* Exported macros -----------------------------------------------------------*/
#define Check_Rate 0.85f
#define Check_Torque 5.5

/* Exported types ------------------------------------------------------------*/
class Class_Shoot
{
    public:
    // 初始化函数,绑定三个摩擦轮电机,和检测射出的力矩阈值
    void Shoot_Init(Class_Motor_DJI_C620 __Motor_Instances[3],const float &__Fire_Torque,const float &__Increase_Value,const float &__Decrease_Value,
    const Enum_Slope_First &__Slope_First = Slope_First_REAL);

    void Dial_Init (void);

    // 定时器回调函数，用于控制
    void Shoot_TIM_Calculate_PeriodElapsedCallback();

    // 设置摩擦轮速度
    inline void Set_Target_Motor_Omega(const float &__Target_Motor_Omega);

    inline void Set_Shoot_Fire_Torque(const float &__Fire_Torque);

    inline void Set_Shoot_Connect_Flag(const bool &__Connect_Flag);

    inline bool Get_Shoot_Connect_Flag() const;

    inline bool Get_Shoot_Speed_Up_Flag() const;

    inline uint16_t Get_Shoot_Num(float &__Shoot_Num) const;

    bool Check_Shoot_Speed_Up_Flag();

    bool Check_Shoot_Success_Flag();

    private:
    //电机示例
    Class_Slope Slope_Motor_Omega[3];
    
    Class_Motor_DJI_C620* Motor_Instances[3];
    
    //目标的摩擦轮转速
    float Target_Motor_Omega;
    
    //射出弹丸数量
    uint16_t Shoot_Num;

    uint8_t Shoot_Success_Count = 0;

    //加速完成标志位
    bool Speed_Up_Flag;

    //发射力矩，用于判断是否成功将弹丸发射出去
    float Fire_Torque = 0.0f; 

    //连接标志位，在物理连接成功后再尝试电气连接
    bool Connect_Flag = false;

};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/
inline void Class_Shoot::Set_Target_Motor_Omega(const float &__Target_Motor_Omega)
{
    Target_Motor_Omega = __Target_Motor_Omega;
}

inline void Class_Shoot::Set_Shoot_Fire_Torque(const float &__Fire_Torque)
{
    Fire_Torque = __Fire_Torque;
}

inline uint16_t Class_Shoot::Get_Shoot_Num(float &__Shoot_Num) const
{
    return Shoot_Num;
}

inline void Class_Shoot::Set_Shoot_Connect_Flag(const bool &__Connect_Flag)
{
    Connect_Flag = __Connect_Flag;
}

inline bool Class_Shoot::Get_Shoot_Connect_Flag() const
{
    return Connect_Flag;
}

inline bool Class_Shoot::Get_Shoot_Speed_Up_Flag() const
{
    return Speed_Up_Flag;
}