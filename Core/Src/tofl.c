
#include <string.h>
#include <stdio.h>
#include "main.h"
#include "tofl_driver.h"

// The single definition of the TOF device handle (declared extern in tofl_driver.h)
VL53L0X_Dev_t Dev =
{
  .I2cHandle = &hI2cHandler,
  .I2cDevAddr = PROXIMITY_I2C_ADDRESS
};

static void PROXIMITY_MspInit(void);

/**
  * @brief  VL53L0X proximity sensor Initialization.
  */
void PROXIMITY_Init(void)
{
  uint16_t vl53l0x_id = 0;
  VL53L0X_DeviceInfo_t VL53L0X_DeviceInfo;

  /* Initialize IO interface */
  SENSOR_IO_Init();
  PROXIMITY_MspInit();

  memset(&VL53L0X_DeviceInfo, 0, sizeof(VL53L0X_DeviceInfo_t));

  if (VL53L0X_ERROR_NONE == VL53L0X_GetDeviceInfo(&Dev, &VL53L0X_DeviceInfo))
  {
    if (VL53L0X_ERROR_NONE == VL53L0X_RdWord(&Dev, VL53L0X_REG_IDENTIFICATION_MODEL_ID, (uint16_t *) &vl53l0x_id))
    {
      if (vl53l0x_id == VL53L0X_ID)
      {
        if (VL53L0X_ERROR_NONE == VL53L0X_DataInit(&Dev))
        {
          Dev.Present = 1;
          SetupSingleShot(Dev);
        }
        else
        {
          printf("VL53L0X Time of Flight Failed to send its ID!\n");
        }
      }
    }
    else
    {
      printf("VL53L0X Time of Flight Failed to Initialize!\n");
    }
  }
  else
  {
    printf("VL53L0X Time of Flight Failed to get infos!\n");
  }
}


/**
  * @brief  VL53L0X proximity sensor Msp Initialization.
  */
static void PROXIMITY_MspInit(void)
{
  GPIO_InitTypeDef GPIO_InitStruct;

  /*Configure GPIO pin : VL53L0X_XSHUT_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(VL53L0X_XSHUT_GPIO_Port, &GPIO_InitStruct);

  HAL_GPIO_WritePin(VL53L0X_XSHUT_GPIO_Port, VL53L0X_XSHUT_Pin, GPIO_PIN_SET);

  HAL_Delay(1000);
}


/**
  * @brief  Get distance from VL53L0X proximity sensor.
  * @retval Distance in mm, or PROXIMITY_INVALID if the sensor is missing or
  *         the I2C/API call failed.
  *
  * Like ST's Proximity example, the distance is returned even when RangeStatus
  * is non-zero (sigma/signal limit, out of range). Out of range reads ~8190 mm,
  * so it is still "far"; rejecting those made every reading look invalid.
  */
static int8_t  lastApiError    = 0;
static uint8_t lastRangeStatus = 0;

uint16_t PROXIMITY_GetDistance(void)
{
  VL53L0X_RangingMeasurementData_t RangingMeasurementData;

  if (!Dev.Present)
  {
    lastApiError = VL53L0X_ERROR_CONTROL_INTERFACE;
    return PROXIMITY_INVALID;
  }

  memset(&RangingMeasurementData, 0, sizeof(RangingMeasurementData));
  lastApiError    = VL53L0X_PerformSingleRangingMeasurement(&Dev, &RangingMeasurementData);
  lastRangeStatus = RangingMeasurementData.RangeStatus;

  if (lastApiError != VL53L0X_ERROR_NONE)
  {
    return PROXIMITY_INVALID;
  }

  return RangingMeasurementData.RangeMilliMeter;
}

uint8_t PROXIMITY_IsPresent(void)            { return Dev.Present; }
int8_t  PROXIMITY_GetLastError(void)         { return lastApiError; }
uint8_t PROXIMITY_GetLastRangeStatus(void)   { return lastRangeStatus; }
