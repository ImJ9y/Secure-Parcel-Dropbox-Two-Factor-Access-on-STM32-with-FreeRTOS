#ifndef TOFL_FUNCS_H
#define TOFL_FUNCS_H


#define PROXIMITY_I2C_ADDRESS         ((uint16_t)0x0052)
#define VL53L0X_ID                    ((uint16_t)0xEEAA)

#define VL53L0X_XSHUT_Pin GPIO_PIN_6
#define VL53L0X_XSHUT_GPIO_Port GPIOC

// Includes ------------------------------------------------------------------*/
#include "vl53l0x_def.h"
#include "vl53l0x_api.h"
#include "vl53l0x_tof.h"

// Define variables for the TOF sensor
extern I2C_HandleTypeDef hI2cHandler;
extern VL53L0X_Dev_t Dev;   // defined once in tofl.c


// Functions for the TOF sensor (public API)
void PROXIMITY_Init(void);
uint16_t PROXIMITY_GetDistance(void);

extern void SENSOR_IO_Init(void); //What is extern? Maybe remove






#endif /* TOFL_FUNCS_H */