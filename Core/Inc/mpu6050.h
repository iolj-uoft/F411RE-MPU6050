/*
 * MPU-6050.h
 *
 *  Created on: Jul 29, 2026
 *      Author: yang
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "stm32f4xx_hal.h"

typedef struct {
	float ax_g, ay_g, az_g;
	float gx_dps, gy_dps, gz_dps;
	float temp_c;
} MPU6050_Data;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU6050_CalibrateGyro(uint16_t samples);
HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_Data *out);

void MPU6050_GetGyroBias(float *gyro_bias_x, float *gyro_bias_y, float *gyro_bias_z);




#endif /* INC_MPU6050_H_ */
