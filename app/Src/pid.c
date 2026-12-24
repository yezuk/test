#include <stdint.h>
float Target,Actual,Out=0;
float Kp=1,Ki=0,Kd=0;
float Error0,Error1,ErrorInt;

float In_Target,In_Actual,In_Out=0;
float In_Kp=4.8,In_Ki=0.09,In_Kd=0;
float In_Error0,In_Error1,In_ErrorInt;

float Out_Target,Out_Actual,Out_Out=0;
float Out_Kp=0.5,Out_Ki=0,Out_Kd=0.1;
float Out_Error0,Out_Error1,Out_ErrorInt=0;
int32_t Location=0;
int16_t Speed=0;
// void PID_OUT()
// {
//   // speed=TB6612_GetSpeed();
//   Actual=TB6612_GetSpeed();
//   Error1=Error0;
//   Error0=Target-Actual;
//   if (Ki!=0)
//   {
//     ErrorInt += Error0;
//   }else{ErrorInt=0;}
//
//   Out = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1);
//
//   if (Out > 100) { Out = 100; }
//   if (Out < -100) { Out = -100; }
// }
//
//
void PID_Location()
{
    //区别
    Actual+=TB6612_GetSpeed();

    Error1=Error0;
    Error0=Target-Actual;

    if (Ki!=0)
    {
        ErrorInt += Error0;
    }else{ErrorInt=0;}

    Out = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1);

    if (Out > 100) { Out = 100; }
    if (Out < -100) { Out = -100; }
}
#define MAX_INTEGRAL_SPEED 1000.0  // 速度环积分上限
#define MAX_INTEGRAL_POS   200.0   // 位置环积分上限
void PID_Double()
{
    Speed=TB6612_GetSpeed();
    Location+=Speed;

    //inner****************************
    In_Actual=Speed;
    In_Error1=In_Error0;
    In_Error0=In_Target-In_Actual;
    In_ErrorInt += In_Error0;
    if (In_ErrorInt > MAX_INTEGRAL_SPEED)
    {
        In_ErrorInt = MAX_INTEGRAL_SPEED;
    }
    else if (In_ErrorInt < -MAX_INTEGRAL_SPEED)
    {
        In_ErrorInt = -MAX_INTEGRAL_SPEED;
    }

    In_Out = In_Kp * In_Error0 + In_Ki * In_ErrorInt + In_Kd * (In_Error0 - In_Error1);

    if (In_Out > 100) { In_Out = 100; }
    if (In_Out < -100) { In_Out = -100; }
    //outer************
    // Out_Actual=Location;
    Out_Actual=angle_L;
    Out_Error1=Out_Error0;
    Out_Error0=Out_Target-Out_Actual;

    if ((Out_ErrorInt < MAX_INTEGRAL_POS && Out_ErrorInt > -MAX_INTEGRAL_POS) ||
        (Out_Error0 * Out_ErrorInt < 0))
    {
        Out_ErrorInt += Out_Error0;
    }
    if (Out_ErrorInt > MAX_INTEGRAL_POS) Out_ErrorInt = MAX_INTEGRAL_POS;
    if (Out_ErrorInt < -MAX_INTEGRAL_POS) Out_ErrorInt = -MAX_INTEGRAL_POS;
    Out_Out = Out_Kp * Out_Error0 + Out_Ki * Out_ErrorInt + Out_Kd * (Out_Error0 - Out_Error1);

    if (Out_Out > 18) { Out_Out = 18; }
    if (Out_Out < -18) { Out_Out = -18; }
    In_Target = Out_Out;
}
