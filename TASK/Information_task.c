
#include <stdlib.h>
#include "Information_task.h"
#include "remote_control.h"
#include "usart.h"
#include "Buzzer_task.h"
#include "cmsis_os.h"
#include "referee.h"
#include "kalman.h"
#include "CAN_receive.h"
#include "arm_math.h"
#include "math.h"
uint8_t Mode=0;

extKalman_t steering_speed_ref[4];




void Information_task(void const *pvParameters)
{

    osDelay(500);

    for(uint8_t i=0;i<4;i++)
    {
        KalmanCreate(&steering_speed_ref[i],0.5f,0.5f);
    }

    while(1)
    {

        Set_Mode(&Mode);

        for(uint8_t i=0;i<4;i++)
        {
            Chassis.steering_motor_speed[i].ref=KalmanFilter(&steering_speed_ref[i],(float)steering_motor[i].speed_rpm*0.10472f);
        }

        osDelay(1);


    }

}


void Set_Mode(uint8_t* mode)
{
	if(RC->rc.s[0]==0x02)
        *mode=BT_Control;
    else if( RC->rc.s[0]==0x03)
        *mode=Remote_Chassis;
    else if( RC->rc.s[0]==0x01)
        *mode=Stop;
}


/**********************************************************************************************************/

int y_all_cnt=0,x_all_cnt=0;
int y_cnt=0,x_cnt=0;


void User_Function_task(void const *pvParameters)
{

    osDelay(500);

    while(1)
    {









        osDelay(10);
    }

}


