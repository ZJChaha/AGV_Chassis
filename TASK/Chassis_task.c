#include "Chassis_task.h"
#include "Buzzer_task.h"
#include "Information_task.h"
#include "Can_receive.h"
#include "remote_control.h"

#include "cmsis_os.h"
#include <stdlib.h>
#include "arm_math.h"
#include "pid.h"

Chassis_para Chassis;





void Chassis_task(void const *pvParameters)
{


    osDelay(500);



    while(1)
    {		

        if(Mode==Stop)
        {
            for(uint8_t i=0;i<4;i++)
            {
                Chassis.steering_motor_speed[i].out=0;
                Chassis.traveling_motor_speed[i].out=0;
            }
            CAN_cmd_chassis(&Chassis);
        }
        else
        {
            Chassis_Data_update(&Chassis,&Mode);
            Chassis_kinematics_calc(&Chassis);

            for(uint8_t i=0;i<4;i++)
            {

                Chassis.traveling_motor_speed[i].out=PID_calc(&traveling_motor_v[i],Chassis.traveling_motor_speed[i].ref,Chassis.traveling_motor_speed[i].set);
                Chassis.steering_motor_speed[i].out=PID_calc(&steering_motor_v[i],Chassis.steering_motor_speed[i].ref,
                         PID_calc(&steering_motor_p[i],Chassis.steering_motor_angle[i].ref,Chassis.steering_motor_angle[i].set));
            }

            CAN_cmd_chassis(&Chassis);
        }

        osDelay(2);
			
    }
}






	
	
void Chassis_Data_update(Chassis_para *para,const uint8_t* mode)
{

	if(*mode==Remote_Chassis)
	{

        if(RC->rc.s[1]==3)
        {
            para->Speed.x=-((float)RC->rc.ch[0]/660.0f)*Chassis_Speed_MAX;
            para->Speed.y=-((float)RC->rc.ch[1]/660.0f)*Chassis_Speed_MAX;
            para->Speed.w=-((float)RC->rc.ch[2]/660.0f)*Rotate_Speed;
        }
        else if(RC->rc.s[1]==1)
        {
            para->Speed.x=-((float)RC->rc.ch[0]/660.0f)*8000.f;
            para->Speed.y=-((float)RC->rc.ch[1]/660.0f)*8000.f;
            para->Speed.w=-((float)RC->rc.ch[2]/660.0f)*18000;
        }
	} 

	else
	{
        para->Speed.x=0;
        para->Speed.y=0;
        para->Speed.w=0;
	}

}
	
	
	
void Chassis_kinematics_calc(Chassis_para *para)
{

    float W=para->Speed.w*Chassis_Radius*SQRT_Half;
    para->traveling_motor_speed[0].set= -sqrtf(powf(para->Speed.y-W,2)
                                              +powf(para->Speed.x-W,2));
    para->traveling_motor_speed[1].set= -sqrtf(powf(para->Speed.y-W,2)
                                              +powf(para->Speed.x+W,2));
    para->traveling_motor_speed[2].set= sqrtf(powf(para->Speed.y+W,2)
                                              +powf(para->Speed.x+W,2));
    para->traveling_motor_speed[3].set= sqrtf(powf(para->Speed.y+W,2)
                                              +powf(para->Speed.x-W,2));

    if(!(para->Speed.x==0 && para->Speed.y==0 && para->Speed.w==0))
    {
        para->steering_motor_angle[0].set= atan2f((para->Speed.x-W),(para->Speed.y-W))*Rad_to_Angle;
        para->steering_motor_angle[1].set= atan2f((para->Speed.x+W),(para->Speed.y-W))*Rad_to_Angle;
        para->steering_motor_angle[2].set= atan2f((para->Speed.x+W),(para->Speed.y+W))*Rad_to_Angle;
        para->steering_motor_angle[3].set= atan2f((para->Speed.x-W),(para->Speed.y+W))*Rad_to_Angle;
    }

    for(uint8_t i=0;i<4;i++)
    {
        if(para->angle[i].set-para->angle[i].ref>3*PI/4)
        {
            para->angle[i].ref+=2*PI;
        }
        else if(para->angle[i].set-para->angle[i].ref<-3*PI/4)
        {
            para->angle[i].ref-=2*PI;
        }
    }

}






