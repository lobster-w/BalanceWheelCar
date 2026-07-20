/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __AX_FILTER_KF_H
#define __AX_FILTER_KF_H

/* Includes ------------------------------------------------------------------*/	 
#include "stm32f4xx.h"

// 接口函数
float AX_IMU_KF_GetPitch(float acc_pitch, float gyro) ;  //计算俯仰角
float AX_IMU_KF_GetRoll(float acc_roll, float gyro);  //计算横滚角

#endif 