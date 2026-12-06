/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"

#include "wifi.h"
#include "wifi_secrets.h"
#include "tofl_driver.h"
#include "nfc.h"
#include "watchdog.h"

#include <stdlib.h>     /* strtol */
#include <string.h>     /* strncmp, strcmp, strlen */


#include "stm32l475e_iot01_tsensor.h"   /* BSP driver for the HTS221 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  ST_IDLE = 0,      /* locked, empty, sleeping                */
  ST_DELIVERY,      /* chute open, waiting for a package      */
  ST_STORED,        /* package inside, locked                 */
  ST_RETRIEVAL,     /* owner authenticated, lock open         */
  ST_ALARM          /* failed authentication                  */
} State_t;

typedef enum {
  EV_DELIVERY_REQUEST = 0,
  EV_PACKAGE_PRESENT,
  EV_PACKAGE_REMOVED,
  EV_AUTH_OK,
  EV_AUTH_FAIL,
  EV_TIMEOUT,
  EV_TEMP,
  EV_SCAN_START,    /* delivery scan began: it now owns the timeout   */
  EV_NO_PACKAGE     /* delivery scan ended without seeing a package   */
} EventType_t;

typedef struct {
  EventType_t type;
  int32_t     value;   /* event data; for EV_TIMEOUT = timer generation */
  TickType_t  tick;    /* when it was posted (1 tick = 1 ms)            */
} Event_t;

typedef struct {
  char text[64];
} WifiMsg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Task notification bits: the native FreeRTOS form of thread flags */
#define FLAG_BUTTON           (1UL << 0)
#define FLAG_TOF              (1UL << 1)
#define FLAG_NFC              (1UL << 2)   /* GPO ISR -> NfcTask: phone tapped     */
#define FLAG_NFC_AUTH         (1UL << 3)   /* NfcTask -> ButtonTask: password OK   */

#define EVENT_QUEUE_LEN       16
#define DEBOUNCE_MS           50

/* State timeouts in ms */
#define TIMEOUT_DELIVERY_MS   30000
#define TIMEOUT_RETRIEVAL_MS  60000
#define TIMEOUT_ALARM_MS      10000

/* Stack depths are in WORDS (1 word = 4 bytes) */
#define STACK_STATE           384
#define STACK_BUTTON          512
#define STACK_MONITOR         384

#define PRIO_STATE            (tskIDLE_PRIORITY + 4)
#define PRIO_BUTTON           (tskIDLE_PRIORITY + 3)
#define PRIO_MONITOR          (tskIDLE_PRIORITY + 1)
#define MONITOR_PERIOD_MS     60000   /* was 10 s; fewer wake-ups */

/* Lock / servo pulse widths on TIM2 (1 count = 1 us, period 20 ms) */
#define LOCK_CLOSED_US        1000    /* 1 ms pulse: locked */
#define LOCK_OPEN_US          2000    /* 2 ms pulse: open   */

#define ALARM_BLINK_MS        250     /* LED2 toggle period during Alarm */

#define SIMULATE_SENSORS      1       /* 1 = button also drives each state (NFC still works) */
#define LONG_PRESS_MS         1000    /* simulation: long press = wrong token */

#define STACK_WIFI            512     /* words; driver calls + printf */
#define PRIO_WIFI             (tskIDLE_PRIORITY + 1)   /* lowest: the driver busy-waits */

#define WIFI_TXQ_LEN          8

#define STACK_NFC             512     /* words; M24SR driver + printf */
#define PRIO_NFC              (tskIDLE_PRIORITY + 2)   /* below Button: driver polls I2C */

/* Delivery scan: 10 of 30 readings (1 per second) below 75 mm = package in */
#define DELIVERY_SAMPLES      25
#define DELIVERY_SAMPLE_MS    1000
#define DELIVERY_HITS_NEEDED  5
#define DELIVERY_NEAR_MM      75

/* Retrieval gesture code: near -> far -> near within 60 s */
#define RETRIEVAL_WINDOW_MS   60000
#define RETRIEVAL_SAMPLE_MS   250
#define CODE_NEAR_MM          75
#define CODE_FAR_MIN_MM       150
#define CODE_FAR_MAX_MM       300

#define CHECKIN_FAST_MS       3000    /* check-in while someone is sending commands */
#define FAST_WINDOW_MS        60000   /* stay fast this long after the last command */
#define CHECKIN_MS            30000   /* status line when nothing else is sent */
#define CMD_LISTEN_MS         1000    /* how long to wait for a command reply */
#define WIFI_RX_LEN           32      /* longest command we accept */

#define SETPOINT_MIN_C        5
#define SETPOINT_MAX_C        35
#define SETPOINT_DEFAULT_C    22
#define TEMP_PLACEHOLDER_TENTHS 230   /* 23.0 C until EnvTask reads the HTS221 */

#define WIFI_RETRIES          2       /* attempts per message */
#define WIFI_INIT_RETRY       3       /* extra module-init attempts after the first */
#define WIFI_INIT_RETRY_MS    2000    /* pause between module-init attempts */
#define WIFI_SETTLE_MS        100     /* pause after closing a connection */

#define STACK_ENV             256     /* words */
#define PRIO_ENV              (tskIDLE_PRIORITY + 1)
#define ENV_PERIOD_MS         30000   /* read every 30 s, as in the proposal */
#define HEATER_BAND_TENTHS    5       /* hysteresis: +-0.5 C around the setpoint */
#define I2C_WAIT_MS           100     /* give up on the bus after 100 ms */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
TaskHandle_t      stateTaskHandle   = NULL;
TaskHandle_t      buttonTaskHandle  = NULL;
TaskHandle_t      monitorTaskHandle = NULL;
TaskHandle_t      nfcTaskHandle     = NULL;

/* Sensor Based Tasks */
TaskHandle_t      deliveryTaskHandle = NULL;
// TaskHandle_t      packagePresentTaskHandle = NULL;
TaskHandle_t      packageRetrievalTaskHandle = NULL;

QueueHandle_t     eventQueue        = NULL;
SemaphoreHandle_t i2cMutex          = NULL;  /* I2C2: VL53L0X, HTS221, M24SR */
SemaphoreHandle_t logMutex          = NULL;  /* printf from several tasks    */
TimerHandle_t     stateTimer        = NULL;

TimerHandle_t     alarmBlinkTimer   = NULL;

static volatile State_t  currentState   = ST_IDLE;
static volatile uint32_t timerGen       = 0;
static volatile uint32_t droppedEvents  = 0;

extern SPI_HandleTypeDef hspi;   /* the WiFi driver's SPI3 handle (es_wifi_io.c) */
TaskHandle_t      wifiTaskHandle    = NULL;

QueueHandle_t     wifiTxQueue       = NULL;
static volatile uint32_t wifiDropped = 0;

/* Interface with EnvTask (Phase 2): each variable has exactly one writer */
volatile int32_t  tempTenthsC = TEMP_PLACEHOLDER_TENTHS;  /* written by EnvTask   */
volatile int32_t  setpointC   = SETPOINT_DEFAULT_C;       /* written by WiFiTask  */

extern volatile uint32_t sleepCount;   /* counted in freertos.c */

TaskHandle_t      envTaskHandle  = NULL;
static volatile uint8_t heaterOn = 0;   /* written by EnvTask only */
static uint8_t    tempSensorOk   = 0;

#if WDT_TEST_COMMAND
static volatile uint8_t wdtTestHang = 0;   /* set by the "HANG" phone command */
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void StateTask(void *arg);
static void ButtonTask(void *arg);
static void MonitorTask(void *arg);
static void StateTimerCallback(TimerHandle_t t);
static void post_event(EventType_t type, int32_t value);
static void enter_state(State_t s);
static const char *state_name(State_t s);
void log_printf(const char *fmt, ...);

static void AlarmBlinkCallback(TimerHandle_t t);
static void lock_set(uint32_t pulse_us);

static void WiFiTask(void *arg);

void notify_phone(const char *fmt, ...);
static const char *state_message(State_t s);

/* Sensor scans (run in ButtonTask context) */
static uint16_t tof_read_mm(void);
static void DeliveryTask(void);
static void PackageRetrievalTask(void);

static void format_checkin(char *buf, size_t len);
static void handle_command(char *cmd);
static int  wifi_exchange(const char *text, char *rx, uint16_t rxMax, uint16_t *rxLen);

static void EnvTask(void *arg);
static void led2_idle_level(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
  (void)file;
  for (int i = 0; i < len; i++)
  {
    if (ptr[i] == '\n')
    {
      uint8_t cr = '\r';      /* terminals need \r\n to start a new line */
      HAL_UART_Transmit(&huart1, &cr, 1, HAL_MAX_DELAY);
    }
    HAL_UART_Transmit(&huart1, (uint8_t *)&ptr[i], 1, HAL_MAX_DELAY);
  }
  return len;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  wdt_capture_reset_cause();   /* read why we (re)started before anything clears it */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();

  // Initialize the VL53L0X ToF sensor (re-inits I2C2 through the BSP handle)
  PROXIMITY_Init();
  printf("ToF sensor: %s\n", PROXIMITY_IsPresent() ? "ready" : "NOT FOUND");


  /* USER CODE BEGIN 2 */
  printf("Reset cause: %s\n", wdt_reset_cause());

  /* Start the lock PWM on LED1 (PA5, TIM2_CH1). Pulse 1000 = closed. */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);

  /* HTS221 on I2C2 via the BSP: 1 Hz continuous conversion */
  tempSensorOk = (BSP_TSENSOR_Init() == TSENSOR_OK);
  printf("HTS221 init %s\n", tempSensorOk ? "OK" : "FAILED");
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  i2cMutex = xSemaphoreCreateMutex();   /* has priority inheritance */
  logMutex = xSemaphoreCreateMutex();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* One-shot timer, re-armed with a new period on every state change */
  stateTimer = xTimerCreate("stateTmr",
		  pdMS_TO_TICKS(TIMEOUT_DELIVERY_MS),
		  pdFALSE,            /* one-shot */
		  (void *)0,          /* timer ID = generation */
		  StateTimerCallback);

  /* Auto-reload timer that blinks LED2 while in Alarm */
  alarmBlinkTimer = xTimerCreate("alarmBlink",
                                 pdMS_TO_TICKS(ALARM_BLINK_MS),
                                 pdTRUE,            /* auto-reload */
                                 NULL,
                                 AlarmBlinkCallback);
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  eventQueue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(Event_t));

  wifiTxQueue = xQueueCreate(WIFI_TXQ_LEN, sizeof(WifiMsg_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  configASSERT(i2cMutex && logMutex && stateTimer && alarmBlinkTimer && eventQueue && wifiTxQueue);

  xTaskCreate(StateTask,   "State",   STACK_STATE,   NULL, PRIO_STATE,   &stateTaskHandle);
  xTaskCreate(ButtonTask,  "Button",  STACK_BUTTON,  NULL, PRIO_BUTTON,  &buttonTaskHandle);
  xTaskCreate(MonitorTask, "Monitor", STACK_MONITOR, NULL, PRIO_MONITOR, &monitorTaskHandle);
  xTaskCreate(WiFiTask,    "WiFi",    STACK_WIFI,    NULL, PRIO_WIFI,    &wifiTaskHandle);
  xTaskCreate(EnvTask,     "Env",     STACK_ENV,     NULL, PRIO_ENV,     &envTaskHandle);
  xTaskCreate(NfcTask,     "NFC",     STACK_NFC,     NULL, PRIO_NFC,     &nfcTaskHandle);
  xTaskCreate(WatchdogTask, "WDT",    STACK_WDT,     NULL, PRIO_WDT,     &wdtTaskHandle);

  configASSERT(stateTaskHandle && buttonTaskHandle && monitorTaskHandle && wifiTaskHandle &&
               envTaskHandle && nfcTaskHandle && wdtTaskHandle);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10D19CE4;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 79;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, M24SR64_Y_RF_DISABLE_Pin|ISM43362_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, USB_OTG_FS_PWR_EN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPBTLE_RF_SPI3_CSN_GPIO_Port, SPBTLE_RF_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(VL53L0X_XSHUT_GPIO_Port, VL53L0X_XSHUT_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED3_WIFI__LED4_BLE_GPIO_Port, LED3_WIFI__LED4_BLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SPSGRF_915_SPI3_CSN_GPIO_Port, SPSGRF_915_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ISM43362_SPI3_CSN_GPIO_Port, ISM43362_SPI3_CSN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : M24SR64_Y_RF_DISABLE_Pin ISM43362_RST_Pin ISM43362_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = M24SR64_Y_RF_DISABLE_Pin|ISM43362_RST_Pin|ISM43362_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin ISM43362_DRDY_EXTI1_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin|SPSGRF_915_GPIO3_EXTI5_Pin|SPBTLE_RF_IRQ_EXTI6_Pin|ISM43362_DRDY_EXTI1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : NFC_GPO_Pin */
  GPIO_InitStruct.Pin = NFC_GPO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(NFC_GPO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON_EXTI13_Pin */
  GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON_EXTI13_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_A5_Pin ARD_A4_Pin ARD_A3_Pin ARD_A2_Pin
                           ARD_A1_Pin ARD_A0_Pin */
  GPIO_InitStruct.Pin = ARD_A5_Pin|ARD_A4_Pin|ARD_A3_Pin|ARD_A2_Pin
                          |ARD_A1_Pin|ARD_A0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D1_Pin ARD_D0_Pin */
  GPIO_InitStruct.Pin = ARD_D1_Pin|ARD_D0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D10_Pin SPBTLE_RF_RST_Pin ARD_D9_Pin */
  GPIO_InitStruct.Pin = ARD_D10_Pin|SPBTLE_RF_RST_Pin|ARD_D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D7_Pin */
  GPIO_InitStruct.Pin = ARD_D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D12_Pin ARD_D11_Pin */
  GPIO_InitStruct.Pin = ARD_D12_Pin|ARD_D11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D3_Pin */
  GPIO_InitStruct.Pin = ARD_D3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARD_D6_Pin */
  GPIO_InitStruct.Pin = ARD_D6_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG_ADC_CONTROL;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARD_D6_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin LED2_Pin
                           SPSGRF_915_SDN_Pin ARD_D5_Pin SPSGRF_915_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin|SPSGRF_915_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : DFSDM1_DATIN2_Pin DFSDM1_CKOUT_Pin */
  GPIO_InitStruct.Pin = DFSDM1_DATIN2_Pin|DFSDM1_CKOUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_DFSDM1;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : QUADSPI_CLK_Pin QUADSPI_NCS_Pin OQUADSPI_BK1_IO0_Pin QUADSPI_BK1_IO1_Pin
                           QUAD_SPI_BK1_IO2_Pin QUAD_SPI_BK1_IO3_Pin */
  GPIO_InitStruct.Pin = QUADSPI_CLK_Pin|QUADSPI_NCS_Pin|OQUADSPI_BK1_IO0_Pin|QUADSPI_BK1_IO1_Pin
                          |QUAD_SPI_BK1_IO2_Pin|QUAD_SPI_BK1_IO3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_QUADSPI;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : INTERNAL_UART3_TX_Pin INTERNAL_UART3_RX_Pin */
  GPIO_InitStruct.Pin = INTERNAL_UART3_TX_Pin|INTERNAL_UART3_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI0_Pin LSM6DSL_INT1_EXTI11_Pin ARD_D2_Pin HTS221_DRDY_EXTI15_Pin
                           PMOD_IRQ_EXTI12_Pin */
  GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI0_Pin|LSM6DSL_INT1_EXTI11_Pin|ARD_D2_Pin|HTS221_DRDY_EXTI15_Pin
                          |PMOD_IRQ_EXTI12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_PWR_EN_Pin SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin STSAFE_A100_RESET_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_PWR_EN_Pin|SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|STSAFE_A100_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : VL53L0X_GPIO1_EXTI7_Pin */
  GPIO_InitStruct.Pin = VL53L0X_GPIO1_EXTI7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(VL53L0X_GPIO1_EXTI7_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LSM3MDL_DRDY_EXTI8_Pin */
  GPIO_InitStruct.Pin = LSM3MDL_DRDY_EXTI8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LSM3MDL_DRDY_EXTI8_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OTG_FS_VBUS_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_VBUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OTG_FS_VBUS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_ID_Pin USB_OTG_FS_DM_Pin USB_OTG_FS_DP_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_ID_Pin|USB_OTG_FS_DM_Pin|USB_OTG_FS_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PMOD_SPI2_SCK_Pin */
  GPIO_InitStruct.Pin = PMOD_SPI2_SCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PMOD_SPI2_SCK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PMOD_UART2_CTS_Pin PMOD_UART2_RTS_Pin PMOD_UART2_TX_Pin PMOD_UART2_RX_Pin */
  GPIO_InitStruct.Pin = PMOD_UART2_CTS_Pin|PMOD_UART2_RTS_Pin|PMOD_UART2_TX_Pin|PMOD_UART2_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D15_Pin ARD_D14_Pin */
  GPIO_InitStruct.Pin = ARD_D15_Pin|ARD_D14_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ---------- printf guarded by a Mutex (call from tasks only) ---------- */
void log_printf(const char *fmt, ...){
	va_list args;
	xSemaphoreTake(logMutex, portMAX_DELAY);
	va_start(args, fmt);
	vprintf(fmt, args);
	va_end(args);
	xSemaphoreGive(logMutex);
}

/* ---------- Interrupts: only set a notification bit (deferred work) ---------- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	BaseType_t woken = pdFALSE;

	if((GPIO_Pin == BUTTON_EXTI13_Pin) && (buttonTaskHandle != NULL)){
		xTaskNotifyFromISR(buttonTaskHandle, FLAG_BUTTON, eSetBits, &woken);
	}

	// PC7 is added here in phase 2
	if ((GPIO_Pin == NFC_GPO_Pin) && (nfcTaskHandle != NULL)) {
		xTaskNotifyFromISR(nfcTaskHandle, FLAG_NFC, eSetBits, &woken);  /* phone tapped the tag */
	}

	if (GPIO_Pin == ISM43362_DRDY_EXTI1_Pin) {
		SPI_WIFI_ISR();          /* WiFi module has data ready */
	}

	portYIELD_FROM_ISR(woken); // switch now if a higher-priority take woke
}

/* ---------- Post an event to the state machine without blocking ---------- */
static void post_event(EventType_t type, int32_t value){
	Event_t ev = {type, value, xTaskGetTickCount()};

	if (xQueueSend(eventQueue, &ev, 0) != pdPASS){
		droppedEvents++; //It won't block here - the timer task also calls this
	}
}

/* ---------- Hooks used by NfcTask (nfc.c) ---------- */
int App_NfcArmed(void)
{
  return (currentState == ST_STORED);
}

/* Correct password: ButtonTask runs the gesture scan, so a button press and
 * an NFC write can never start two scans at the same time. */
void App_NfcPasswordOk(void)
{
  xTaskNotify(buttonTaskHandle, FLAG_NFC_AUTH, eSetBits);
}

void App_NfcPasswordBad(void)
{
  post_event(EV_AUTH_FAIL, 0);
}

/* ---------- Software timer callback: runs in the timer service task ---------- */
static void StateTimerCallback(TimerHandle_t  t){
	post_event(EV_TIMEOUT, (int32_t)(uint32_t) pvTimerGetTimerID(t));
}

/* Set the lock/servo position: TIM2 CH1 compare value = pulse width in us */
static void lock_set(uint32_t pulse_us)
{
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_us);
}

/* Runs in the timer service task every ALARM_BLINK_MS while in Alarm */
static void AlarmBlinkCallback(TimerHandle_t t)
{
  (void)t;
  if (currentState != ST_ALARM)
  {
    /* A blink that fired just as the alarm ended: LED2 goes back to the heater */
    led2_idle_level();
    return;
  }
  HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
}

/* ---------- State entry actions ---------- */
static void enter_state(State_t s)
{
  currentState = s;

  /* New generation: a timeout already queued for the old state is ignored */
  timerGen++;
  vTimerSetTimerID(stateTimer, (void *)timerGen);
  xTimerStop(stateTimer, 0);

  /* Leaving any state turns the alarm off */
  xTimerStop(alarmBlinkTimer, 0);
  led2_idle_level();          /* alarm over: LED2 shows the heater again */

  switch (s)
  {
    case ST_IDLE:                       /* empty and locked */
      lock_set(LOCK_CLOSED_US);
      break;

    case ST_DELIVERY:                   /* chute open for the courier */
      lock_set(LOCK_OPEN_US);
      xTimerChangePeriod(stateTimer, pdMS_TO_TICKS(TIMEOUT_DELIVERY_MS), 0);
      break;

    case ST_STORED:                     /* package inside, locked */
      lock_set(LOCK_CLOSED_US);
      break;

    case ST_RETRIEVAL:                  /* owner authenticated, lock open */
      lock_set(LOCK_OPEN_US);
      xTimerChangePeriod(stateTimer, pdMS_TO_TICKS(TIMEOUT_RETRIEVAL_MS), 0);
      break;

    case ST_ALARM:                      /* failed authentication, stays locked */
      lock_set(LOCK_CLOSED_US);
      xTimerStart(alarmBlinkTimer, 0);
      xTimerChangePeriod(stateTimer, pdMS_TO_TICKS(TIMEOUT_ALARM_MS), 0);
      break;

    default:
      lock_set(LOCK_CLOSED_US);
      break;
  }

  notify_phone("[%lu s] %s: %s\n", (unsigned long)(xTaskGetTickCount() / 1000),
               state_name(s), state_message(s));

  log_printf("[%lu ms] -> %s\n", (unsigned long)xTaskGetTickCount(), state_name(s));
}

static const char *state_name(State_t s)
{
  switch (s)
  {
    case ST_IDLE:      return "IDLE";
    case ST_DELIVERY:  return "DELIVERY";
    case ST_STORED:    return "PACKAGE_STORED";
    case ST_RETRIEVAL: return "RETRIEVAL";
    case ST_ALARM:     return "ALARM";
    default:           return "?";
  }
}

/* ---------- State machine task: the only task that changes state ---------- */
static void StateTask(void *arg)
{
  Event_t ev;
  (void)arg;

  log_printf("Project 2 start\n");
  enter_state(ST_IDLE);

  for (;;)
  {
    wdt_wait(WDT_STATE);                       /* idle until an event arrives */
    BaseType_t got = xQueueReceive(eventQueue, &ev, portMAX_DELAY);
    wdt_kick(WDT_STATE);
    if (got != pdPASS)
    {
      continue;
    }

    //Drop a timeout that belongs to a state we already left
    if ((ev.type == EV_TIMEOUT) && ((uint32_t)ev.value != timerGen))
    {
      continue;
    }

    switch (currentState)
    {
      case ST_IDLE:
        if (ev.type == EV_DELIVERY_REQUEST)        enter_state(ST_DELIVERY);
        break;

      case ST_DELIVERY:
        if (ev.type == EV_PACKAGE_PRESENT)         enter_state(ST_STORED);
        else if (ev.type == EV_SCAN_START)         xTimerStop(stateTimer, 0);
        else if ((ev.type == EV_TIMEOUT) ||
                 (ev.type == EV_NO_PACKAGE))       enter_state(ST_IDLE);
        break;

      case ST_STORED:
        if (ev.type == EV_AUTH_OK)                 enter_state(ST_RETRIEVAL);
        else if (ev.type == EV_AUTH_FAIL)          enter_state(ST_ALARM);
        break;

      case ST_RETRIEVAL:
        if (ev.type == EV_PACKAGE_REMOVED)         enter_state(ST_IDLE);
        else if (ev.type == EV_TIMEOUT)            enter_state(ST_STORED);  //relock
        break;

      case ST_ALARM:
        if (ev.type == EV_TIMEOUT)                 enter_state(ST_STORED);
        break;

      default:
        enter_state(ST_IDLE);
        break;
    }
  }
}

/* ---------- Button deferred task: debounce, then post an event ---------- */
static void ButtonTask(void *arg)
{
  uint32_t bits;
  (void)arg;

  for (;;)
  {
    /* Sleep until the ISR sets a bit; clear all bits on exit */
    wdt_wait(WDT_BUTTON);
    xTaskNotifyWait(0, 0xFFFFFFFFUL, &bits, portMAX_DELAY);
    wdt_kick(WDT_BUTTON);

    /* NFC password accepted (from NfcTask): start the gesture scan */
    if (bits & FLAG_NFC_AUTH)
    {
      if (currentState == ST_STORED)
      {
        log_printf("NFC: starting retrieval scan\n");
        PackageRetrievalTask();              /* blocks up to 60 s */
        xTaskNotifyWait(0, 0xFFFFFFFFUL, NULL, 0);   /* drop presses/taps made during the scan */
      }
      continue;
    }

    if (bits & FLAG_BUTTON)
    {
      vTaskDelay(pdMS_TO_TICKS(DEBOUNCE_MS));
      xTaskNotifyWait(0, FLAG_BUTTON, NULL, 0);    /* discard bounce bits, keep NFC */

      /* Released within 50 ms = bounce, not a real press */
      if (HAL_GPIO_ReadPin(BUTTON_EXTI13_GPIO_Port, BUTTON_EXTI13_Pin) != GPIO_PIN_RESET)
      {
        continue;
      }

#if SIMULATE_SENSORS
      /* Test mode: measure how long the button is held (max 3 s) */
      TickType_t start = xTaskGetTickCount();
      while ((HAL_GPIO_ReadPin(BUTTON_EXTI13_GPIO_Port, BUTTON_EXTI13_Pin) == GPIO_PIN_RESET) &&
             ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(3000)))
      {
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      xTaskNotifyWait(0, FLAG_BUTTON, NULL, 0);    /* discard release bounce, keep NFC */
      BaseType_t longPress = ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(LONG_PRESS_MS));

      /* The button stands in for whichever sensor would fire in this state */
      switch (currentState)
      {
        case ST_IDLE:
          log_printf("Button: delivery request\n");
          post_event(EV_DELIVERY_REQUEST, 0);
          break;

        case ST_DELIVERY:
          // (void)longPress;
          log_printf("Button: expecting package...\n");
          DeliveryTask();                    /* blocks up to 30 s */
          xTaskNotifyWait(0, 0xFFFFFFFFUL, NULL, 0);   /* drop presses made during the scan */
          break;

        case ST_STORED:
          PackageRetrievalTask();            /* blocks up to 60 s */
          xTaskNotifyWait(0, 0xFFFFFFFFUL, NULL, 0);
          break;

        case ST_RETRIEVAL:
          log_printf("SIM: package removed\n");
          post_event(EV_PACKAGE_REMOVED, 0);
          break;

        default:   /* Alarm: the button does nothing */
          break;
      }
#else
      log_printf("Button: delivery request\n");
      post_event(EV_DELIVERY_REQUEST, 0);
#endif
    }
  }
}

/* ---------- Debug monitor: stack and heap use every 60 s (Requirement 7) ---------- */
static void MonitorTask(void *arg)
{
  (void)arg;

  uint32_t lastSleeps = 0;          /* above for (;;) */

  for (;;)
  {
    wdt_wait(WDT_MONITOR);
    vTaskDelay(pdMS_TO_TICKS(MONITOR_PERIOD_MS));
    wdt_kick(WDT_MONITOR);

    log_printf("--- %lu ms | state %s | dropped events %lu ---\n",
               (unsigned long)xTaskGetTickCount(),
               state_name(currentState),
               (unsigned long)droppedEvents);

    // High-water mark = the LEAST free stack ever seen, in words
    log_printf("Stack free (bytes): State %lu, Button %lu, Monitor %lu\n",
               (unsigned long)(uxTaskGetStackHighWaterMark(stateTaskHandle)   * sizeof(StackType_t)),
               (unsigned long)(uxTaskGetStackHighWaterMark(buttonTaskHandle)  * sizeof(StackType_t)),
               (unsigned long)(uxTaskGetStackHighWaterMark(monitorTaskHandle) * sizeof(StackType_t)));

    log_printf("Heap: free %u, minimum ever free %u, total %u bytes\n",
               (unsigned)xPortGetFreeHeapSize(),
               (unsigned)xPortGetMinimumEverFreeHeapSize(),
               (unsigned)configTOTAL_HEAP_SIZE);

    if (wifiTaskHandle != NULL)
    {
      log_printf("WiFi: stack free %lu bytes, dropped notifications %lu\n",
                 (unsigned long)(uxTaskGetStackHighWaterMark(wifiTaskHandle) * sizeof(StackType_t)),
                 (unsigned long)wifiDropped);
    }

    uint32_t s = sleepCount;      /* inside the loop, after the other prints */
    log_printf("Sleep entries in last %d s: %lu\n", MONITOR_PERIOD_MS / 1000,
               (unsigned long)(s - lastSleeps));
    lastSleeps = s;

    log_printf("Env: stack free %lu bytes\n",
               (unsigned long)(uxTaskGetStackHighWaterMark(envTaskHandle) * sizeof(StackType_t)));
    if (nfcTaskHandle != NULL)
    {
      log_printf("NFC: stack free %lu bytes\n",
                 (unsigned long)(uxTaskGetStackHighWaterMark(nfcTaskHandle) * sizeof(StackType_t)));
    }
    log_printf("WDT: stack free %lu bytes\n",
               (unsigned long)(uxTaskGetStackHighWaterMark(wdtTaskHandle) * sizeof(StackType_t)));
  }
}
/* ---------- Queue a notification for WiFiTask (never blocks the caller) ---------- */
void notify_phone(const char *fmt, ...)
{
  WifiMsg_t msg;
  va_list args;

  va_start(args, fmt);
  vsnprintf(msg.text, sizeof(msg.text), fmt, args);
  va_end(args);

  if (xQueueSend(wifiTxQueue, &msg, 0) != pdPASS)
  {
    wifiDropped++;
  }
}

/* Human-readable text for each state */
static const char *state_message(State_t s)
{
  switch (s)
  {
    case ST_IDLE:      return "Box empty and locked";
    case ST_DELIVERY:  return "Delivery started, chute open";
    case ST_STORED:    return "Package stored, box locked";
    case ST_RETRIEVAL: return "Owner verified, box unlocked";
    case ST_ALARM:     return "ALERT: wrong token, alarm on";
    default:           return "Unknown state";
  }
}

/* ---------- Status line: state, temperature, setpoint ---------- */
static void format_checkin(char *buf, size_t len)
{
  int32_t t = tempTenthsC;
  const char *sign = (t < 0) ? "-" : "";
  if (t < 0) t = -t;

  snprintf(buf, len, "[%lu s] %s, TEMP %s%ld.%ld C, set %ld C, heater %s\n",
           (unsigned long)(xTaskGetTickCount() / 1000), state_name(currentState),
           sign, (long)(t / 10), (long)(t % 10), (long)setpointC, heaterOn ? "ON" : "OFF");
}

/* ---------- Commands from the phone: SET <n>, STATUS ---------- */
static void handle_command(char *cmd)
{
  /* Cut the line at the first \r or \n */
  for (char *p = cmd; *p != '\0'; p++)
  {
    if ((*p == '\r') || (*p == '\n')) { *p = '\0'; break; }
  }

  log_printf("WiFi <- %s\n", cmd);

  if (strncmp(cmd, "SET ", 4) == 0)
  {
    char *end;
    long value = strtol(cmd + 4, &end, 10);

    if ((end != cmd + 4) && (value >= SETPOINT_MIN_C) && (value <= SETPOINT_MAX_C))
    {
      setpointC = (int32_t)value;
      xTaskNotifyGive(envTaskHandle);    /* re-check the heater now, not in 30 s */
      notify_phone("Setpoint set to %ld C\n", value);
    }
    else
    {
      notify_phone("Invalid setpoint, use SET %d..%d\n", SETPOINT_MIN_C, SETPOINT_MAX_C);
    }
  }
  else if (strcmp(cmd, "STATUS") == 0)
  {
    char line[64];
    format_checkin(line, sizeof(line));
    notify_phone("%s", line);
  }
#if WDT_TEST_COMMAND
  else if (strcmp(cmd, "HANG") == 0)
  {
    /* after a reset the box starts in IDLE, so only test when it's empty */
    if (currentState != ST_IDLE)
    {
      notify_phone("HANG refused: only allowed in IDLE (box empty)\n");
    }
    else
    {
      /* Env limit 15 s + supervisor check 2 s + IWDG 8 s */
      notify_phone("Watchdog test: Env task will hang, reset in ~25 s\n");
      wdtTestHang = 1;
      xTaskNotifyGive(envTaskHandle);    /* wake it now instead of in 30 s */
    }
  }
#endif
  else
  {
    notify_phone("Unknown command. Use SET <n> or STATUS\n");
  }
}

/* ---------- One exchange: connect, send a line, listen for a reply, close ----------
 * Retries once if the connection or send fails, and pauses after every close so the
 * module is ready for the next connection. */
static int wifi_exchange(const char *text, char *rx, uint16_t rxMax, uint16_t *rxLen)
{
  static const uint8_t serverIp[4] = SERVER_IP;
  uint16_t sent;

  *rxLen = 0;

  for (int attempt = 1; attempt <= WIFI_RETRIES; attempt++)
  {
    wdt_kick(WDT_WIFI);                      /* each attempt may block up to 30 s */
    if (WIFI_OpenClientConnection(0, WIFI_TCP_PROTOCOL, "notify",
                                  serverIp, SERVER_PORT, 0) != WIFI_STATUS_OK)
    {
      log_printf("WiFi: listener not reachable (try %d)\n", attempt);
      vTaskDelay(pdMS_TO_TICKS(WIFI_SETTLE_MS));
      continue;
    }

    if (WIFI_SendData(0, (const uint8_t *)text, (uint16_t)strlen(text),
                      &sent, 1000) == WIFI_STATUS_OK)
    {
      log_printf("WiFi -> %s", text);

      if (WIFI_ReceiveData(0, (uint8_t *)rx, rxMax, rxLen, CMD_LISTEN_MS) != WIFI_STATUS_OK)
      {
        *rxLen = 0;                 /* nothing typed, or receive failed */
      }

      WIFI_CloseClientConnection(0);
      vTaskDelay(pdMS_TO_TICKS(WIFI_SETTLE_MS));   /* let the module settle */
      return 1;
    }

    log_printf("WiFi: send failed (try %d)\n", attempt);
    WIFI_CloseClientConnection(0);
    vTaskDelay(pdMS_TO_TICKS(WIFI_SETTLE_MS));
  }

  wifiDropped++;                    /* both attempts failed */
  return 0;
}

/* ---------- WiFi task: joins the hotspot (Phase 4, step W2) ---------- */
static void WiFiTask(void *arg)
{
  uint8_t mac[6];
  uint8_t ip[4];
  (void)arg;

  vTaskDelay(pdMS_TO_TICKS(1000));
  log_printf("WiFi: initializing module...\n");
  {
    int attempt = 0;

    wdt_kick(WDT_WIFI);
    while (WIFI_Init() != WIFI_STATUS_OK)    /* each call resets the module */
    {
      wdt_kick(WDT_WIFI);
      if (attempt >= WIFI_INIT_RETRY)
      {
        log_printf("WiFi: module init FAILED after %d retries\n", WIFI_INIT_RETRY);
        wdt_stop(WDT_WIFI);                  /* no module: don't reset over it */
        wifiTaskHandle = NULL;               /* MonitorTask skips a deleted task */
        vTaskDelete(NULL);                   /* stop this task only */
      }
      attempt++;
      log_printf("WiFi: module init failed, retry %d/%d in %d ms\n",
                 attempt, WIFI_INIT_RETRY, WIFI_INIT_RETRY_MS);
      vTaskDelay(pdMS_TO_TICKS(WIFI_INIT_RETRY_MS));
    }
  }

  if (WIFI_GetMAC_Address(mac, sizeof(mac)) == WIFI_STATUS_OK)
  {
    log_printf("WiFi: module ready, MAC %02X:%02X:%02X:%02X:%02X:%02X\n",
               mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  }

  log_printf("WiFi: joining %s...\n", WIFI_SSID);
  wdt_kick(WDT_WIFI);
  while (WIFI_Connect(WIFI_SSID, WIFI_PASSWORD, WIFI_ECN_WPA2_PSK) != WIFI_STATUS_OK)
  {
    log_printf("WiFi: join failed, retrying in 5 s\n");
    vTaskDelay(pdMS_TO_TICKS(5000));
    wdt_kick(WDT_WIFI);                      /* hotspot off is not a hang: keep retrying */
  }

  if (WIFI_GetIP_Address(ip, sizeof(ip)) == WIFI_STATUS_OK)
  {
    log_printf("WiFi: connected, IP %d.%d.%d.%d\n", ip[0], ip[1], ip[2], ip[3]);
  }

  if (wdt_reset_was_watchdog())
  {
    notify_phone("Box restarted by the watchdog (a task was stuck)\n");
  }

  /* ---- Main loop: send each notification; every 30 s of quiet, check in ---- */
  {
    WifiMsg_t  msg;
    char       reply[WIFI_RX_LEN];
    uint16_t   rlen;
    TickType_t fastUntil = 0;          /* end of "conversation mode" */

    for (;;)
    {
      /* Fast check-ins for a minute after a command, slow ones otherwise */
      TickType_t wait = ((int32_t)(fastUntil - xTaskGetTickCount()) > 0)
                        ? pdMS_TO_TICKS(CHECKIN_FAST_MS)
                        : pdMS_TO_TICKS(CHECKIN_MS);

      wdt_wait(WDT_WIFI);
      BaseType_t got = xQueueReceive(wifiTxQueue, &msg, wait);
      wdt_kick(WDT_WIFI);
      if (got != pdPASS)
      {
        format_checkin(msg.text, sizeof(msg.text));   /* quiet: status line */
      }

      if (wifi_exchange(msg.text, reply, sizeof(reply) - 1, &rlen) && (rlen > 0))
      {
        reply[rlen] = '\0';
        handle_command(reply);
        fastUntil = xTaskGetTickCount() + pdMS_TO_TICKS(FAST_WINDOW_MS);
      }
    }
  }
}

/* ---------- SPI3 interrupt: drives the WiFi driver's SPI transfers ---------- */
void SPI3_IRQHandler(void)
{
  HAL_SPI_IRQHandler(&hspi);
}

/* LED2 when no alarm is running: shows the simulated heater */
static void led2_idle_level(void)
{
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, heaterOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---------- Env task: read the HTS221, hold the setpoint with a simulated heater ---------- */
static void EnvTask(void *arg)
{
  (void)arg;

  for (;;)
  {
#if WDT_TEST_COMMAND
    if (wdtTestHang)
    {
      /* watchdog demo: act like a task stuck on a dead sensor */
      log_printf("Env: simulating a stuck sensor (watchdog test)\n");
      for (;;)
      {
      }
    }
#endif

    /* 1. Read the sensor; the I2C bus is shared with ToF and NFC */
    if (tempSensorOk && (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(I2C_WAIT_MS)) == pdTRUE))
    {
      float c = BSP_TSENSOR_ReadTemp();
      xSemaphoreGive(i2cMutex);

      if ((c > -40.0f) && (c < 120.0f))        /* HTS221 range: reject bus garbage */
      {
        tempTenthsC = (int32_t)(c * 10.0f + ((c >= 0.0f) ? 0.5f : -0.5f));
      }
      else
      {
        log_printf("Env: bad reading, kept last value\n");
      }
    }
    else
    {
      log_printf("Env: I2C busy or sensor missing, skipped\n");
    }

    /* 2. Heater with hysteresis: on below setpoint-0.5 C, off above setpoint+0.5 C */
    int32_t target = setpointC * 10;
    uint8_t was = heaterOn;
    if (tempTenthsC < target - HEATER_BAND_TENTHS)      heaterOn = 1;
    else if (tempTenthsC > target + HEATER_BAND_TENTHS) heaterOn = 0;

    if (currentState != ST_ALARM) led2_idle_level();   /* the alarm blink owns LED2 */

    /* 3. Report */
    int32_t t = tempTenthsC, a = (t < 0) ? -t : t;
    log_printf("Env: %s%ld.%ld C, setpoint %ld C, heater %s\n", (t < 0) ? "-" : "",
               (long)(a / 10), (long)(a % 10), (long)setpointC, heaterOn ? "ON" : "OFF");
    if (heaterOn != was)
    {
      notify_phone("Heater %s at %s%ld.%ld C (setpoint %ld C)\n", heaterOn ? "ON" : "OFF",
                   (t < 0) ? "-" : "", (long)(a / 10), (long)(a % 10), (long)setpointC);
    }

    /* 4. Sleep 30 s, or wake at once when the phone changes the setpoint */
    wdt_wait(WDT_ENV);
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ENV_PERIOD_MS));
    wdt_kick(WDT_ENV);
  }
}


/* ---------- ToF read shared by both scans ----------
 * I2C2 is shared (VL53L0X, HTS221, M24SR), so the read holds i2cMutex.
 * Returns PROXIMITY_INVALID if the bus is busy or the measurement failed. */
static uint16_t tof_read_mm(void)
{
  uint16_t mm = PROXIMITY_INVALID;

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) != pdTRUE)
  {
    log_printf("ToF: I2C bus busy, reading skipped\n");
    return PROXIMITY_INVALID;
  }

  mm = PROXIMITY_GetDistance();
  xSemaphoreGive(i2cMutex);

  if (mm == PROXIMITY_INVALID)
  {
    log_printf("ToF: read failed (present %u, api error %d)\n",
               PROXIMITY_IsPresent(), PROXIMITY_GetLastError());
  }
  return mm;
}

/* ---------- Delivery scan ----------
 * Runs in ButtonTask context after a button press in DELIVERY (which is only
 * reachable from IDLE). Takes one ToF reading per second for up to 30 s.
 * 10 readings below DELIVERY_NEAR_MM (need not be consecutive) = package is in
 * -> EV_PACKAGE_PRESENT (to STORED). Otherwise EV_NO_PACKAGE (back to IDLE). */
static void DeliveryTask(void)
{
  uint32_t   hits = 0;
  TickType_t lastWake;

  /* The scan now owns the delivery timeout: stop the 30 s state timer */
  post_event(EV_SCAN_START, 0);
  log_printf("Delivery scan: %d readings, need %d below %d mm\n",
             DELIVERY_SAMPLES, DELIVERY_HITS_NEEDED, DELIVERY_NEAR_MM);

  lastWake = xTaskGetTickCount();
  for (uint32_t i = 0; i < DELIVERY_SAMPLES; i++)
  {
    wdt_kick(WDT_BUTTON);                    /* the scan runs in ButtonTask */
    if (currentState != ST_DELIVERY)
    {
      return;                                /* state left under us: abandon */
    }

    uint16_t mm = tof_read_mm();
    if (mm < DELIVERY_NEAR_MM)
    {
      hits++;
    }
    log_printf("Delivery scan %2lu/%d: %u mm (hits %lu/%d)\n",
               (unsigned long)(i + 1), DELIVERY_SAMPLES, mm,
               (unsigned long)hits, DELIVERY_HITS_NEEDED);

    if (hits >= DELIVERY_HITS_NEEDED)
    {
      log_printf("Package detected\n");
      post_event(EV_PACKAGE_PRESENT, 0);
      return;
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(DELIVERY_SAMPLE_MS));
  }

  log_printf("No package detected\n");
  post_event(EV_NO_PACKAGE, 0);
}

/* ---------- Retrieval (gesture code) scan ----------
 * Runs in ButtonTask context after a button press in STORED, or after
 * NfcTask accepts the NFC password (FLAG_NFC_AUTH). Within
 * RETRIEVAL_WINDOW_MS the owner must produce, in this order:
 *   1. a reading below CODE_NEAR_MM            (hand close)
 *   2. a reading in (CODE_FAR_MIN_MM, CODE_FAR_MAX_MM)  (hand pulled back)
 *   3. a reading below CODE_NEAR_MM            (hand close again)
 * Readings in between that don't match the current step are ignored; each
 * step only becomes reachable once the previous one has been seen.
 * Success -> EV_AUTH_OK (RETRIEVAL). Window expires -> EV_AUTH_FAIL (ALARM). */
static void PackageRetrievalTask(void)
{
  uint32_t   step = 0;                       /* steps completed, 0..3 */
  TickType_t start = xTaskGetTickCount();
  TickType_t lastWake = start;

  log_printf("Code scan: near / far / near within %d s\n", RETRIEVAL_WINDOW_MS / 1000);

  while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(RETRIEVAL_WINDOW_MS))
  {
    wdt_kick(WDT_BUTTON);                    /* the scan runs in ButtonTask */
    if (currentState != ST_STORED)
    {
      return;
    }

    uint16_t mm = tof_read_mm();
    BaseType_t near = (mm < CODE_NEAR_MM);
    BaseType_t far  = (mm > CODE_FAR_MIN_MM) && (mm < CODE_FAR_MAX_MM);

    if (((step == 0) && near) || ((step == 1) && far) || ((step == 2) && near))
    {
      step++;
      log_printf("Code step %lu/3 OK (%u mm)\n", (unsigned long)step, mm);
    }

    if (step == 3)
    {
      log_printf("Code sequence accepted\n");
      post_event(EV_AUTH_OK, 0);
      return;
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(RETRIEVAL_SAMPLE_MS));
  }

  log_printf("Code sequence timed out at step %lu/3\n", (unsigned long)step);
  post_event(EV_AUTH_FAIL, 0);
}


/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
	(void)argument;
	vTaskDelete(NULL);   /* not used: our tasks are created in RTOS_THREADS */
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
