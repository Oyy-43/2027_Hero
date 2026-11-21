#pragma once
/* Includes ------------------------------------------------------------------*/
#include "alg_smc.h"
#include "alg_basic.h"
#include "main.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
enum BoundaryLayerType
{
    Constant_rate = 0,                  //常数型边界层
    Exponential_rate = 1,               //指数型边界层
};                                                                                     

enum  SMC_Improvement_e
{
    None = 0X00,                        //0000 0000(无)
    Improvement_0 = 0x01,               //0000 0001(todo0)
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
        SMC_Control_Type __control_type,BoundaryLayerType __type,SMC_Improvement_e __improvement);  

    //定时调用计算函数
    float SMC_Calculate(float target,float current,float current_dot,float d_t,float angle_period = 0.0f);

    float SMC_Phi_Calculate(float Current_S);
private:
    
    float C = 0.0f;                     //滑膜面上调整参数C
    float Eta = 0.0f;                   //切换面强度
    float K = 0.0f;                     //逼近滑膜面强度,K越大，在相平面上趋近滑膜面的速度越快
    float J = 0.0f;                     //系统转动惯量
    float Target = 0.0f;                //目标
    float Last_Target = 0.0f;           //上一次目标
    float Target_Dot = 0.0f;            //目标一次差分
    float Last_Target_Dot = 0.0f;       //上一次目标一阶差分
    float Target_DDot = 0.0f;           //目标二次差分
    float Error = 0.0f;                 //误差
    float Last_Err= 0.0f;               //上一次误差
    float Err_Dot = 0.0f;               //误差一阶差分
    float Err_Zone = 0.0f;              //误差死区
    float Output = 0.0f;                //控制器输出
    float Max_Output = 0.0f;            //控制器输出最大值
    float Sta = 0.0f;                   //边界层厚度设置
    float S = 0.0f;                     //滑膜面

    SMC_Control_Type Control_Type = SMC_Control_Type_Position;  //控制器类型
    BoundaryLayerType type = Exponential_rate;          //边界层类型
    SMC_Improvement_e improvement = None;            //改进方式
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

