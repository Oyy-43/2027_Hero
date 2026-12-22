#pragma once
/* Includes ------------------------------------------------------------------*/
#include "alg_smc.h"
#include "alg_basic.h"
#include "main.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
enum ReachingLawType
{
    Constant_rate = 0,                  //常数型到达律
    Exponential_rate = 1,               //指数型到达律
};

enum BoundaryLayerType
{
    Sign = 0,                    //符号函数型边界层
    Saturated = 1,               //线性饱和边界层
};                                                                                     

enum  SMC_Improvement_e
{
    None = 0X00,                        //0000 0000(无)
    NFTSMC = 0x01,                      //启用NFTSMC改进(非奇异快速终端滑膜控制)
    Improvement_1 = 0x02,               //0000 0010(todo1)
    Improvement_2 = 0x04,               //0000 0100(todo2)
    Improvement_3 = 0x08,               //0000 1000(todo3)
    Improvement_4 = 0x10,               //0001 0000(todo4)
    Improvement_5 = 0x20,               //0010 0000(todo5)
    Improvement_6 = 0x40,               //0100 0000(todo6)
    ERRHandle = 0x80,                 //1000 0000(异常处理)
};

enum SMC_Control_Type
{
    SMC_Control_Type_Position = 0,                 //位置环
    SMC_Control_Type_Velocity = 1,                 //速度环
};
class Class_SMC
{ 
public:
    //初始化滑膜控制器参数
    void Init(float C,float Eta,float K,float J,float __Sta,float __Err_Zone,float __Max_Out,
        float __Beta,float __Y1,float __Y2,
        SMC_Control_Type __control_type,ReachingLawType __reaching_type,BoundaryLayerType __boundary_type,SMC_Improvement_e __improvement);

    //定时调用计算函数
    float SMC_Calculate(float target,float current,float current_dot,float d_t,float angle_period = 0.0f);

    float SMC_Phi_Calculate(float Current_S);
private:
    //滑膜控制器参数
    float C = 0.0f;                     //滑膜面上调整参数C(相当于NFTSMC的alpha)
    float Beta = 0.0f;                  //滑膜面上调整参数Beta(仅NFTSMC使用，用于速度项的系数)
    float Eta = 0.0f;                   //切换面强度(相当于NFTSMC的K1)
    float K = 0.0f;                     //逼近滑膜面的指数项,K越大，在相平面上趋近滑膜面的速度越快
    float J = 0.0f;                     //系统转动惯量
    float Y1 = 0.0f;                    //位置项的指数项
    float Y2 = 0.0f;                    //速度项的指数项
    float Sta = 0.0f;                   //边界层厚度设置
    float Max_Output = 0.0f;            //控制器输出最大值
    float Err_Zone = 0.0f;              //误差死区
    //滑膜控制器状态量
    float Target = 0.0f;                //目标
    float Last_Target = 0.0f;           //上一次目标
    float Target_Dot = 0.0f;            //目标一次差分
    float Last_Target_Dot = 0.0f;       //上一次目标一阶差分
    float Target_DDot = 0.0f;           //目标二次差分
    float Error = 0.0f;                 //误差
    float Last_Err= 0.0f;               //上一次误差
    float Err_Dot = 0.0f;               //误差一阶差分
    float Output = 0.0f;                //控制器输出
    float S = 0.0f;                     //滑膜面

    SMC_Control_Type Control_Type = SMC_Control_Type_Position;      //控制器类型
    ReachingLawType ReachingType = Exponential_rate;                //到达律类型
    BoundaryLayerType Boundarytype = Saturated;                     //边界层类型
    SMC_Improvement_e improvement = None;                           //改进方式
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

