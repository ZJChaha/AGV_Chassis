//
// Created by ZJC on 2024/1/11.
//

#ifndef SENTRY_EDIT_ALL_STRUCT_H
#define SENTRY_EDIT_ALL_STRUCT_H
#include "stdint.h"
#include "stdbool.h"

typedef struct
{
    float x;
    float y;
    float w;
}Speed_para;

typedef struct
{
    float set;
    float ref;
    float out;
}sys_para;


typedef struct
{
    Speed_para Speed;
    sys_para traveling_motor_speed[4];
    sys_para steering_motor_angle[4];
    sys_para steering_motor_speed[4];
    float Yaw;
    sys_para angle[4];
}Chassis_para;



extern Chassis_para Chassis;












typedef struct {
    float X_last; //上一时刻的最优结果  X(k-|k-1)
    float X_mid;  //当前时刻的预测结果  X(k|k-1)
    float X_now;  //当前时刻的最优结果  X(k|k)
    float P_mid;  //当前时刻预测结果的协方差  P(k|k-1)
    float P_now;  //当前时刻最优结果的协方差  P(k|k)
    float P_last; //上一时刻最优结果的协方差  P(k-1|k-1)
    float kg;     //kalman增益
    float A;      //系统参数
    float B;
    float Q;
    float R;
    float H;
}extKalman_t;






typedef struct
{
    float Pitch_Gyro;
    float Yaw_Gyro;
}imu_t;


















#endif //SENTRY_EDIT_ALL_STRUCT_H
