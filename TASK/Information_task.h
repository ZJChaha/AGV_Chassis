#ifndef INFORMATION_TASK_H
#define INFORMATION_TASK_H

#include "stdint.h"
#include "All_struct.h"

//条件编译判断项
#define Gimbal_test_mode 1  // 0:自检  1:无自检 2:调参模式
#define Chassis_test_mode 0 //0:变速小陀螺  1:无小陀螺
//#define Shoot_test_mode 0 //0:瞄准后开火  1:直接开火
#define Vision_detect_mode 1 //置1为miniPC挂机检测
//#define Game_Mode 0  //置1为比赛模式


//自动模式策略选择
#define Defend 1
#define Right_Front 2
#define Left_Front 3


#define Sub_L_Yaw_init_ecd 90.0f
#define Sub_R_Yaw_init_ecd (-90.0f)

#define Sub_L_Yaw_start_ecd 115.0f
#define Sub_L_Yaw_end_ecd (-82.0f)

#define Sub_R_Yaw_start_ecd (-115.0f)
#define Sub_R_Yaw_end_ecd 82.0f

#define Sub_L_Yaw_Zero_angle (-34.0f)
#define Sub_R_Yaw_Zero_angle (30.0f)


//#define Critical_angle 12.f



#define Mother_Yaw_Middle_ecd (-9.1637f)


#define Yaw_Scan_Speed 0.6f
#define Pitch_Scan_Speed 0.7f


extern uint8_t Mode;
extern uint8_t detect_flag,game_mode;
extern uint8_t select_mode_finish,Auto_Mode_policy;

enum Mode
{

Stop,//断掉所有电机的输出	
Remote_Chassis,//遥控底盘和母云台
Remote_Gimbal,//遥控子云台
Auto,//自动模式
Lock,//锁定所有电机
Gyro,
BT_Control
};







void Information_task(void const *pvParameters);
void Set_Mode(uint8_t* mode);
int abs_i(int n);
void Information_update(void);
void Kalman_filter_init(void);
void User_Function_task(void const *pvParameters);


#endif