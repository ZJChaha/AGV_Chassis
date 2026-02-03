
#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H
//#include "struct_typedef.h"
#include "stdint.h"
#include "All_struct.h"

#define Chassis_Speed_MAX 4000.0f  //单位: rpm
#define Rotate_Speed 10000.f
#define Chassis_Radius 0.247f
#define SQRT_Half 0.707107f
#define Rad_to_Angle 57.29578f
#define PI 3.1415926f

#define LF_Steering_Zero (-67.25f)//112.75f
#define LB_Steering_Zero (-52.f)      //128.00f
#define RB_Steering_Zero (-11.84f)//168.16f   //(-11.84f)
#define RF_Steering_Zero 139.38f//(-40.62f)    //139.38f


extern float relative_angle;

void Chassis_task(void const *pvParameters);
void Chassis_Data_update(Chassis_para *para,const uint8_t* mode);
void Chassis_kinematics_calc(Chassis_para *para);
void Can_data_init(void);
float Gyro_Speed_Calc(float set);


#endif
