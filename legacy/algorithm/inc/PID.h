#ifndef __PID_H__
#define __PID_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include "main.h"

#ifdef __cplusplus
}
#endif

#include <cmath>

typedef struct PID_Params
{
    float Kp = 0.0f;
    float Ki = 0.0f;
    float Kd = 0.0f;
    float dt = 0.001f;
    float Min_Output = 0.0f;    // 输出限幅
    float Max_Output = 0.0f;
    float I_Min = 0.0f;    // 积分限幅
    float I_Max = 0.0f;
    float I_separation_thereshold = 0.0f;       // 积分分离阈值
    bool D_For_Actual = false;                  // 微分先行 对实际值微分
    float Incomplete_D_a = 0.0f;                // 不完全微分系数
    float Output_Offset = 0.0f;                 // 输出偏移
    float Output_Offset_Linear_Range = 0.0f;    // 输出偏移线性化范围
    float Input_Deadzone = 0.0f;                // 输入死区
    float Input_Filter_a = 0.0f;                // 输入滤波系数
    float Output_Filter_a = 0.0f;               // 输出滤波系数
} PID_Params_S;

typedef struct PID_State
{
    float Last_Error = 0.0f;     // 上一次误差
    float Last_I = 0.0f;         // 上一次积分值
    float Last_D = 0.0f;         // 上一次微分值
    float Last_Target = 0.0f;    // 上一次目标值
    float Last_Actual = 0.0f;    // 上一次实际值
    float Last_Output = 0.0f;    // 上一次输出值
} PID_State_S;

typedef float (*FF_Function_t)(float Target, float Last_Target, float dt);

typedef struct PID_FF_Params
{
    float J = 0.0f;
    float F = 0.0f;
    FF_Function_t FF_Function = nullptr;    // 前馈函数指针
} PID_FF_Params_S;

class PID
{
public:
    void init(PID_Params_S params);                           // 初始化PID参数
    void set_PID_Params(PID_Params_S params);                 // 运行时修改PID参数
    void set_FF_Params(PID_FF_Params_S params);               // 运行时修改前馈参数
    void reset(void);                                         // 重置PID历史积累状态
    float update(float Current_Value, float Target_Value);    // 更新PID计算，返回控制量
private:
    PID_Params_S PID_params;
    PID_State_S PID_state;
    PID_FF_Params_S PID_ff_params;
};

#endif