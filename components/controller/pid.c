/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "pid.h"
#include "main.h"

#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

		
		
		
/***************************************************************/
pid_type_def traveling_motor_v[4];
pid_type_def steering_motor_v[4];
pid_type_def steering_motor_p[4];

debug_pid_t debug_pid;
/**************************************************************/		
/*注意：因为pid参数为动态调试，所以调试过程中去掉const关键字，调试完后要重新添加！！！！！*/

/*const*/ float traveling_motor_v_pid[3]={3.8f,0,0};
/*const*/ float steering_motor_v_pid[3]={2500.f,5.f,0};
/*const*/ float steering_motor_p_pid[3]={0.25f,0,0.01f};//0.25   0   0.02

/*const*/
/**************************************************************/
/*注意：因为pid参数为动态调试，所以调试过程中去掉const关键字，调试完后要重新添加！！！！！*/
		
void PID_init(pid_type_def *pid, uint8_t mode, /*const*/ float PID[3], float max_out, float max_iout)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }
    pid->mode = mode;
    pid->Kp = PID[0];
    pid->Ki = PID[1];
    pid->Kd = PID[2];
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;
}



float PID_calc(pid_type_def *pid, float ref, float set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    pid->error[2] = pid->error[1];
    pid->error[1] = pid->error[0];
    pid->set = set;
    pid->fdb = ref;
    pid->error[0] = set - ref;
    if (pid->mode == PID_POSITION)
    {
        pid->Pout = pid->Kp * pid->error[0];
        pid->Iout += pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        LimitMax(pid->Iout, pid->max_iout);
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    else if (pid->mode == PID_DELTA)
    {
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        pid->Iout = pid->Ki * pid->error[0];
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    pid->fdb = pid->set = 0.0f;
}


void All_pid_para_init(void)
{
    for(uint8_t i=0;i<4;i++)
    {
        PID_init(&traveling_motor_v[i],PID_POSITION,traveling_motor_v_pid,15000,2000);
        PID_init(&steering_motor_v[i],PID_POSITION,steering_motor_v_pid,28000,5000);
        PID_init(&steering_motor_p[i],PID_POSITION,steering_motor_p_pid,30,4);
    }

}



void pid_para_realtime_update(pid_type_def *pid,debug_pid_t* para)
{
    pid->Kp=para->Kp;
    pid->Ki=para->Ki;
    pid->Kd=para->Kd;

}


