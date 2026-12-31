#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
struct Joint_parameters
{
    float J;        //转动惯量
    float B;        //粘性阻尼
    float F_c;      //库仑摩擦
    float Eps;      //摩擦尺度
    float Eps_min;  //摩擦尺度下限
};

struct Gravity_parameters
{
    float K;        // Mgr简化为K
    float Gama;     // 质心到转角轴的角度
    float Maxout;   // 重力前馈最大输出
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
class Feedforward
{
public:
    //初始化关节动力参数
    void Init(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min,
        const float __K, const float __Gama, const float __Gravity_Maxout);

    void Reset(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min,
        const float __K, const float __Gama, const float __Gravity_Maxout);

    //进行前馈计算
    float Feedforward_Calculate(const float __Target_Accel, const float __Target_Omega,const float __Beta);
private:
    Joint_parameters Joint_Parameters = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    Gravity_parameters Gravity_Parameters = {0.0f, 0.0f};

    float Gravity_Output = 0.0f;

    float Joint_Output = 0.0f;

    float Max_Out = 0.0f;
    
    float Feedforward_Output = 0.0f;

};
/* Exported function declarations --------------------------------------------*/


