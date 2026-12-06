/*
 * watchdog.c - task supervisor + IWDG (register level, no HAL module needed)
 */
#include <stdio.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "watchdog.h"

extern SemaphoreHandle_t logMutex;   /* main.c */

#define IWDG_KEY_START        0xCCCCU
#define IWDG_KEY_UNLOCK       0x5555U
#define IWDG_KEY_REFRESH      0xAAAAU
#define IWDG_PRESCALER_64     4U                               /* 32 kHz / 64 = 500 Hz */
#define IWDG_RELOAD           (WDT_IWDG_TIMEOUT_MS / 2U - 1U)  /* 4000 counts = 8 s  */

typedef enum { MODE_ACTIVE = 0, MODE_WAITING, MODE_OFF } WdtMode_t;

typedef struct {
  const char          *name;
  uint32_t             maxMs;   /* max time between kicks while working */
  volatile TickType_t  last;
  volatile uint8_t     mode;
} WdtSlot_t;

/* WiFi gets the longest limit: one driver call can take up to 30 s
 * (ES_WIFI_TIMEOUT) and WIFI_Init up to ~65 s with a dead module. */
static WdtSlot_t slots[WDT_COUNT] = {
  [WDT_STATE]   = { "State",    10000, 0, MODE_ACTIVE },
  [WDT_BUTTON]  = { "Button",   10000, 0, MODE_ACTIVE },
  [WDT_MONITOR] = { "Monitor",  10000, 0, MODE_ACTIVE },
  [WDT_WIFI]    = { "WiFi",     75000, 0, MODE_ACTIVE },
  [WDT_ENV]     = { "Env",      15000, 0, MODE_ACTIVE },
  [WDT_NFC]     = { "NFC",      20000, 0, MODE_ACTIVE },
};

TaskHandle_t wdtTaskHandle = NULL;

static const char *resetCause = "unknown";
static int         resetByWatchdog = 0;

void wdt_capture_reset_cause(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))      { resetCause = "watchdog (IWDG)"; resetByWatchdog = 1; }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) { resetCause = "window watchdog"; }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  { resetCause = "software"; }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST))  { resetCause = "power-on / brown-out"; }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  { resetCause = "reset button (NRST)"; }

  __HAL_RCC_CLEAR_RESET_FLAGS();
}

const char *wdt_reset_cause(void)   { return resetCause; }
int wdt_reset_was_watchdog(void)    { return resetByWatchdog; }

void wdt_kick(WdtId_t id)
{
  slots[id].last = xTaskGetTickCount();   /* time first, then mode */
  slots[id].mode = MODE_ACTIVE;
}

void wdt_wait(WdtId_t id)
{
  slots[id].mode = MODE_WAITING;
}

void wdt_stop(WdtId_t id)
{
  slots[id].mode = MODE_OFF;
}

static void iwdg_start(void)
{
  __HAL_DBGMCU_FREEZE_IWDG();        /* don't reset while stopped at a breakpoint */

  IWDG->KR  = IWDG_KEY_START;
  IWDG->KR  = IWDG_KEY_UNLOCK;
  IWDG->PR  = IWDG_PRESCALER_64;
  IWDG->RLR = IWDG_RELOAD;

  for (uint32_t n = 0; (IWDG->SR != 0U) && (n < 1000000U); n++)
  {
    /* wait for PR/RLR update */
  }
  IWDG->KR = IWDG_KEY_REFRESH;
}

void WatchdogTask(void *arg)
{
  int stuck = -1;    /* once a task is stuck we stop refreshing for good */
  (void)arg;

  iwdg_start();      /* started here, after the init code in main() */

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(WDT_CHECK_MS));

    if (stuck < 0)
    {
      TickType_t now = xTaskGetTickCount();

      for (int i = 0; i < WDT_COUNT; i++)
      {
        if ((slots[i].mode == MODE_ACTIVE) &&
            ((now - slots[i].last) > pdMS_TO_TICKS(slots[i].maxMs)))
        {
          stuck = i;
          break;
        }
      }

      if (stuck >= 0)
      {
        /* the stuck task may hold logMutex, so print even without it */
        BaseType_t locked = xSemaphoreTake(logMutex, pdMS_TO_TICKS(100));
        printf("WDT: %s task stuck > %lu ms, reset in < %d s\n",
               slots[stuck].name, (unsigned long)slots[stuck].maxMs,
               WDT_IWDG_TIMEOUT_MS / 1000);
        if (locked == pdTRUE)
        {
          xSemaphoreGive(logMutex);
        }
      }
    }

    if (stuck < 0)
    {
      IWDG->KR = IWDG_KEY_REFRESH;
    }
  }
}
