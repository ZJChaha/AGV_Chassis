

#include <math.h>
#include "CAN_receive.h"

#include "Chassis_task.h"
#include "cmsis_os.h"
#include "Information_task.h"
#include "main.h"


extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;


#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }


motor_measure_t traveling_motor[4];
motor_measure_t steering_motor[4];
extend_angle_t steering_motor_extend[4];
		
		


static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];







void CAN_cmd_chassis(Chassis_para *para)
{
    short motor1,motor2,motor3,motor4;

    motor1=(short)Chassis.traveling_motor_speed[0].out;
    motor2=(short)Chassis.traveling_motor_speed[1].out;
    motor3=(short)Chassis.traveling_motor_speed[2].out;
    motor4=(short)Chassis.traveling_motor_speed[3].out;
    uint32_t send_mail_box;
    chassis_tx_message.StdId = 0x200;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;
    HAL_CAN_AddTxMessage(&hcan1, &chassis_tx_message, chassis_can_send_data, &send_mail_box);

    motor1=(short)Chassis.steering_motor_speed[0].out;
    motor2=(short)Chassis.steering_motor_speed[1].out;
    motor3=(short)Chassis.steering_motor_speed[2].out;
    motor4=(short)Chassis.steering_motor_speed[3].out;
    uint32_t send_mail_box_1;
    chassis_tx_message.StdId = 0x1FF;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;
    HAL_CAN_AddTxMessage(&hcan2, &chassis_tx_message, chassis_can_send_data, &send_mail_box_1);
}





uint8_t rx_data[8];
CAN_RxHeaderTypeDef rx_header;
int count=0;

void CAN_Receive_Callback(CAN_HandleTypeDef *hcan)
{
	HAL_CAN_GetRxMessage(hcan,CAN_RX_FIFO0,&rx_header,rx_data);
	if(hcan == &hcan1)
		{
			switch(rx_header.StdId)
			{
				case 0x201:
				{	
					get_motor_measure(&traveling_motor[0],rx_data);
                    Chassis.traveling_motor_speed[0].ref=traveling_motor[0].speed_rpm;
				}break;
				case 0x202:
				{
					get_motor_measure(&traveling_motor[1],rx_data);
                    Chassis.traveling_motor_speed[1].ref=traveling_motor[1].speed_rpm;
				}break;
				case 0x203:
				{		
					get_motor_measure(&traveling_motor[2],rx_data);
                    Chassis.traveling_motor_speed[2].ref=traveling_motor[2].speed_rpm;
				}break;
				case 0x204:
				{		
					get_motor_measure(&traveling_motor[3],rx_data);
                    Chassis.traveling_motor_speed[3].ref=traveling_motor[3].speed_rpm;
				}break;
            }
		}
		else if(hcan==&hcan2)
		{
			switch(rx_header.StdId)
			{
                case 0x205:
                {
                    get_motor_measure(&steering_motor[0],rx_data)
                    Chassis.steering_motor_angle[0].ref=NormalizeAngle(convert(steering_motor[0].ecd)-LF_Steering_Zero);

                }break;
                case 0x206:
                {
                    get_motor_measure(&steering_motor[1],rx_data)
                    Chassis.steering_motor_angle[1].ref=NormalizeAngle(convert(steering_motor[1].ecd)-LB_Steering_Zero);
                }break;
                case 0x207:
                {
                    get_motor_measure(&steering_motor[2],rx_data)
                    Chassis.steering_motor_angle[2].ref=NormalizeAngle(convert(steering_motor[2].ecd)-RB_Steering_Zero);
                }break;
                case 0x208:
                {
                    get_motor_measure(&steering_motor[3],rx_data)
                    Chassis.steering_motor_angle[3].ref=NormalizeAngle(convert(steering_motor[3].ecd)-RF_Steering_Zero);
                }break;
			}



		}

}

void Extend6020Angle(volatile extend_angle_t *motor, uint16_t raw_angle)
{   
	motor->last_raw_value = motor->raw_value;
	motor->raw_value = raw_angle;
	motor->diff = motor->raw_value - motor->last_raw_value;
	if(motor->diff < -6191)  
	{
		motor->round_cnt++;
	}
	else if(motor->diff>6191)
	{
		motor->round_cnt--;
	}		
	motor->ecd_angle = ((float)motor->raw_value/8191.0f + motor->round_cnt)*360.0f-180.0f;      //8191
}


void Extend2006Angle(volatile extend_angle_t *motor, uint16_t raw_angle)
{
    motor->last_raw_value = motor->raw_value;
    motor->raw_value = raw_angle;
    motor->diff = motor->raw_value - motor->last_raw_value;
    if(motor->diff < -6191)
    {
        motor->round_cnt++;
    }
    else if(motor->diff>6191)
    {
        motor->round_cnt--;
    }
    motor->ecd_angle = ((float)motor->raw_value/8191.0f + motor->round_cnt)*10.0f;      //    360.0f/36.0f 2006?????36:1
}


float convert(uint16_t raw_angle)
{
    float val;
    val=(float)raw_angle*360.0f/8191.0f-180.0f;
    return val;
}

CAN_TxHeaderTypeDef IMU_tx_message;

void Can_Send_IMU_Init(void)
{

    uint32_t send_mail_box_right;
    IMU_tx_message.StdId = 0x41;
    IMU_tx_message.IDE = CAN_ID_STD;
    IMU_tx_message.RTR = CAN_RTR_DATA;
    IMU_tx_message.DLC = 0x08;
    uint8_t data_right[8]={0};
    data_right[0]=0x4A;
    HAL_CAN_AddTxMessage(&hcan2,&IMU_tx_message,data_right,&send_mail_box_right);

    osDelay(2);

    uint32_t send_mail_box_left;
    IMU_tx_message.StdId = 0x39;
    IMU_tx_message.IDE = CAN_ID_STD;
    IMU_tx_message.RTR = CAN_RTR_DATA;
    IMU_tx_message.DLC = 0x08;
    uint8_t data_left[8]={0};
    data_left[0]=0x5A;
    HAL_CAN_AddTxMessage(&hcan2,&IMU_tx_message,data_left,&send_mail_box_left);



    osDelay(5);

    send_mail_box_right=0;
    IMU_tx_message.StdId = 0x41;
    IMU_tx_message.IDE = CAN_ID_STD;
    IMU_tx_message.RTR = CAN_RTR_DATA;
    IMU_tx_message.DLC = 0x08;
    data_right[0]=0x4A;
    HAL_CAN_AddTxMessage(&hcan2,&IMU_tx_message,data_right,&send_mail_box_right);

    osDelay(2);

    send_mail_box_left=0;
    IMU_tx_message.StdId = 0x39;
    IMU_tx_message.IDE = CAN_ID_STD;
    IMU_tx_message.RTR = CAN_RTR_DATA;
    IMU_tx_message.DLC = 0x08;
    data_left[0]=0x5A;
    HAL_CAN_AddTxMessage(&hcan2,&IMU_tx_message,data_left,&send_mail_box_left);

}

float ByteToFloat(unsigned char* arr)
{
    return *((float*)arr);
}

float NormalizeAngle(const float angle) {
    float a = fmodf(angle + PI, 2.f * PI);
    if (a < 0.0f) {
        a += (2.0f * PI);
    }
    return a - PI;
}
