#include "PID.h" // 或者是 "PID.h"
/**
 * @brief 初始化PID参数
 */
static PID_Status_e PID_Param_Init(PID_Info_TypeDef *PID, float Param[PID_PARAMETER_NUM])
{
    if(PID == NULL || Param == NULL || PID->Type == PID_Type_None)
        return PID_FAILED_INIT;
    
    PID->Param.KP = Param[0];
    PID->Param.KI = Param[1];
    PID->Param.KD = Param[2];
    PID->Param.Alpha = Param[3];
    
    // 初始化低通滤波
    if(PID->Param.Alpha > 0.f && PID->Param.Alpha < 1.f)
    LowPassFilter1p_Init(&PID->Dout_LPF, PID->Param.Alpha);
        
    PID->Param.Deadband = Param[4];
    PID->Param.LimitIntegral = Param[5];
    PID->Param.LimitOutput = Param[6];
    PID->ERRORHandler.ErrorCount = 0;
    PID->ERRORHandler.Status = PID_ERROR_NONE;
    return PID_ERROR_NONE;
}

/**
 * @brief 清除计算状态
 */
static void PID_Calc_Clear(PID_Info_TypeDef *PID)
{
    if (PID == NULL) return;
    memset(PID->Err, 0, sizeof(PID->Err));
    PID->Integral = 0;
    PID->Pout = 0;
    PID->Iout = 0;
    PID->Dout = 0;
    PID->Output = 0;
}

void PID_Init(PID_Info_TypeDef *PID, PID_Type_e Type, float Param[PID_PARAMETER_NUM])
{
    if (PID == NULL) return;
    PID->Type = Type;
    PID->PID_Calc_Clear = PID_Calc_Clear;
    PID->PID_Param_Init = PID_Param_Init;

    PID->PID_Calc_Clear(PID);
    PID->ERRORHandler.Status = PID->PID_Param_Init(PID, Param);
}

static void PID_ErrorHandle(PID_Info_TypeDef *PID)
{
    if(isnan(PID->Output) || isinf(PID->Output))
    {
        PID->ERRORHandler.Status = PID_CALC_NANINF;
        PID->ERRORHandler.ErrorCount++;
    }
}
float PID_Calculate(PID_Info_TypeDef *PID, float Target, float Measure)
{       
    if(PID == NULL || PID->ERRORHandler.Status != PID_ERROR_NONE)
    {
        if(PID) PID->PID_Calc_Clear(PID);
        return 0;
    }
  
    PID->Target = Target;
    PID->Measure = Measure;

    /* 更新误差列 */
    PID->Err[2] = PID->Err[1];
    PID->Err[1] = PID->Err[0];
    PID->Err[0] = PID->Target - PID->Measure;
        
    /* 死区检查 */
    if(fabsf(PID->Err[0]) >= PID->Param.Deadband)
    {
        if(PID->Type == PID_POSITION)
        {
            // 积分
            if(PID->Param.KI != 0)
                PID->Integral += PID->Err[0];
            VAL_LIMIT(PID->Integral, -PID->Param.LimitIntegral, PID->Param.LimitIntegral);
      
            PID->Pout = PID->Param.KP * PID->Err[0];
            PID->Iout = PID->Param.KI * PID->Integral;
            PID->Dout = PID->Param.KD * (PID->Err[0] - PID->Err[1]);
            
            // 微分滤波
            if(PID->Param.Alpha > 0.f && PID->Param.Alpha < 1.f)
                PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);

            PID->Output = PID->Pout + PID->Iout + PID->Dout;
        }
        else if(PID->Type == PID_VELOCITY)
        {
            PID->Pout = PID->Param.KP * (PID->Err[0] - PID->Err[1]);
            PID->Iout = PID->Param.KI * PID->Err[0];
            PID->Dout = PID->Param.KD * (PID->Err[0] - 2.f*PID->Err[1] + PID->Err[2]);
            
            if(PID->Param.Alpha > 0.f && PID->Param.Alpha < 1.f)
                PID->Dout = LowPassFilter1p_Update(&PID->Dout_LPF, PID->Dout);
            
            PID->Output += PID->Pout + PID->Iout + PID->Dout;
        }
        VAL_LIMIT(PID->Output, -PID->Param.LimitOutput, PID->Param.LimitOutput);
    }

    PID_ErrorHandle(PID);
    return PID->Output;
}


