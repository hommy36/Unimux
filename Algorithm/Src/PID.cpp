#include "PID.h"


static float Limit(float Value, float Min, float Max)
{
    if (Value > Max)
        return Max;
    else if (Value < Min)
        return Min;
    else
        return Value;
}

static int8_t sign(float x) {
    if (x > 0.0f) return 1;
    else if (x < 0.0f) return -1;
    else return 0;
}

void PID::init(PID_Params_S params)
{
    PID_params = params;
}

void PID::reset()
{
    PID_state.Last_Actual = 0.0f;
    PID_state.Last_Error = 0.0f;
    PID_state.Last_Target = 0.0f;
    PID_state.Last_Output = 0.0f;
    PID_state.Last_I = 0.0f;
    PID_state.Last_D = 0.0f;
}

void PID::set_PID_Params(PID_Params_S params)
{
    PID_params = params;
}

void PID::set_FF_Params(PID_FF_Params_S params)
{
    PID_ff_params = params;
}

/**
 * @brief: PID计算函数 带优化项，优化项参数置 0 则为关闭，不需要显式使能
 * @param: Current_Value 当前值
 * @param: Target_Value 目标值
 * @return: 控制量
 */
float PID::update(float Current_Value, float Target_Value)
{
    float FF = 0.0f;
    if (PID_ff_params.FF_Function != nullptr)   // 前馈函数指针不为空，使用自定义前馈函数
    {
        // 前馈项 + 自定义前馈函数
        FF = PID_ff_params.J * (Target_Value - PID_state.Last_Target) / PID_params.dt +
            PID_ff_params.F * Target_Value +
            PID_ff_params.FF_Function(Target_Value, PID_state.Last_Target, PID_params.dt);
    }
    else
    {
        FF = PID_ff_params.J * (Target_Value - PID_state.Last_Target) / PID_params.dt +
            PID_ff_params.F * Target_Value; // 前馈项
    }

    float Error = Target_Value - Current_Value;

    if (fabs(Error) <= PID_params.Input_Deadzone)   // 输入死区
    {
        PID_state.Last_Error = Error;
        PID_state.Last_Actual = Current_Value;
        PID_state.Last_Target = Target_Value;
        FF = Limit(FF, PID_params.Min_Output, PID_params.Max_Output);
        PID_state.Last_Output = FF;
        return FF; // 如果误差在死区范围内，则将输出设为仅前馈 PID 不参与调控
    }

    // 输入滤波 滤波系数为零时不生效
    Error = Error * (1.0f - PID_params.Input_Filter_a) + PID_state.Last_Error * PID_params.Input_Filter_a;

    float P = PID_params.Kp * Error;    // 比例项

    float I = 0.0f;
    if (fabs(Error) <= PID_params.I_separation_thereshold || PID_params.I_separation_thereshold == 0.0f)
    {
        I = PID_state.Last_I + PID_params.Ki * Error * PID_params.dt;    // 积分项
        I = Limit(I, PID_params.I_Min, PID_params.I_Max);   // 积分限幅
    }
    else
    {
        I = PID_state.Last_I; // 积分分离，积分项保持不变
    }

    float D = 0.0f;
    if (PID_params.D_For_Actual)
    {
        // 微分项 微分先行 对实际值微分 Kd取负，统一参数极性
        D = (-PID_params.Kd) * (Current_Value - PID_state.Last_Actual) / PID_params.dt;
    }
    else
    {
        D = PID_params.Kd * (Error - PID_state.Last_Error) / PID_params.dt; // 微分项
    }
    // 不完全微分 滤波系数为零时不生效
    D = D * (1.0f - PID_params.Incomplete_D_a) + PID_state.Last_D * PID_params.Incomplete_D_a;

    // 输出偏移 Linear_Range>0 时按 |目标|/范围 线性缩小，避免零点附近偏移突变
    float output_offset = PID_params.Output_Offset * static_cast<float>(sign(Target_Value));
    if (PID_params.Output_Offset_Linear_Range > 0.0f)
    {
        output_offset *= Limit(fabs(Target_Value) / PID_params.Output_Offset_Linear_Range, 0.0f, 1.0f);
    }

    float Output = FF + P + I + D + output_offset; // PID输出
    Output = Limit(Output, PID_params.Min_Output, PID_params.Max_Output); // 输出限幅

    // 输出滤波 滤波系数为零时不生效
    Output = Output * (1.0f - PID_params.Output_Filter_a) + PID_state.Last_Output * PID_params.Output_Filter_a;

    PID_state.Last_Error = Error;
    PID_state.Last_Actual = Current_Value;
    PID_state.Last_Target = Target_Value;
    PID_state.Last_Output = Output;
    PID_state.Last_I = I;
    PID_state.Last_D = D;

    return Output;
}