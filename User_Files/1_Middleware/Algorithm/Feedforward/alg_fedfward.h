#pragma once
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "alg_basic.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/
struct Joint_parameters
{
    float J;        // 转动惯量
    float B;        // 粘性阻尼
    float F_c;      //库仑摩擦
    float Eps;      //摩擦尺度
    float Eps_min;  //摩擦尺度下限
};
/* Exported constants --------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/
class Feedforward
{
public:
    //初始化关节动力参数
    void Init(const float __Max_Out, const float __J, const float __B, const float __F_c, const float __Eps, const float __Eps_min);

    //进行前馈计算
    float Feedforward_Calculate(const float __Target_Accel, const float __Target_Omega);
private:
    Joint_parameters Joint_Parameters = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float Max_Out = 0.0f;
    float Feedforward_Output = 0.0f;

};
/* Exported function declarations --------------------------------------------*/


