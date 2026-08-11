/*
 * mpu6050.c
 *
 *  Created on: Jul 29, 2026
 *      Author: yang
 */

#include "mpu6050.h"

#define MPU_ADDR (0x68 << 1)
#define RAD2DEG 57.29578f
#define PWR_MGMT_1 0x6B
#define GYRO_XOUT_H 0x43
#define ACCEL_XOUT_H 0x3B
#define ACCEL_LSB_PER_G 16384.0f
#define GYRO_LSB_PER_DPS 131.0f

static I2C_HandleTypeDef *s_hi2c = NULL;
static float s_gyro_bias_x = 0, s_gyro_bias_y = 0, s_gyro_bias_z = 0; // s_ means static

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c) {
	s_hi2c = hi2c;
	uint8_t wake = 0x01;
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Write(s_hi2c, MPU_ADDR, PWR_MGMT_1, 1, &wake, 1, 100);
	HAL_Delay(100);

	return ret;
}

HAL_StatusTypeDef MPU6050_ReadAll(MPU6050_Data *out) {
	uint8_t raw[14];
	HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(s_hi2c, MPU_ADDR, ACCEL_XOUT_H, 1, raw, 14, 100);

	if (ret != HAL_OK) return ret;

	int16_t ax = (int16_t)(raw[0] << 8 | raw[1]);
	int16_t ay = (int16_t)(raw[2] << 8 | raw[3]);
	int16_t az = (int16_t)(raw[4]  << 8 | raw[5]);
	int16_t t  = (int16_t)(raw[6]  << 8 | raw[7]);
	int16_t gx = (int16_t)(raw[8]  << 8 | raw[9]);
	int16_t gy = (int16_t)(raw[10] << 8 | raw[11]);
	int16_t gz = (int16_t)(raw[12] << 8 | raw[13]);

	out->ax_g = ax / ACCEL_LSB_PER_G;
	out->ay_g = ay / ACCEL_LSB_PER_G;
	out->az_g = az / ACCEL_LSB_PER_G;
	out->temp_c = t / 340.0f + 36.53f;
	out->gx_dps = (gx - s_gyro_bias_x) / GYRO_LSB_PER_DPS;
	out->gy_dps = (gy - s_gyro_bias_y) / GYRO_LSB_PER_DPS;
	out->gz_dps = (gz - s_gyro_bias_z) / GYRO_LSB_PER_DPS;

	return HAL_OK;
}

HAL_StatusTypeDef MPU6050_CalibrateGyro(uint16_t samples) {
	int32_t sx = 0, sy = 0, sz = 0;
	uint16_t ok = 0;

	s_gyro_bias_x = s_gyro_bias_y = s_gyro_bias_z = 0.0f;

	for (uint16_t i = 0; i < samples; i++) {
		MPU6050_Data d;
		if (MPU6050_ReadAll(&d) == HAL_OK) {
			sx += (int32_t)(d.gx_dps * GYRO_LSB_PER_DPS);
			sy += (int32_t)(d.gy_dps * GYRO_LSB_PER_DPS);
			sz += (int32_t)(d.gz_dps * GYRO_LSB_PER_DPS);
			ok++;
		}
		HAL_Delay(2);
	}

	if (ok == 0) return HAL_ERROR;

	s_gyro_bias_x = (float)sx / ok;
	s_gyro_bias_y = (float)sy / ok;
	s_gyro_bias_z = (float)sz / ok;

	return HAL_OK;
}

void MPU6050_GetGyroBias(float *bx, float *by, float* bz) {
	*bx = s_gyro_bias_x;
	*by = s_gyro_bias_y;
	*bz = s_gyro_bias_z;
}









