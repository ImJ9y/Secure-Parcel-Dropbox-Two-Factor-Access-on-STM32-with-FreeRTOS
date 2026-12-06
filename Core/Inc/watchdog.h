/*
 * watchdog.h - task supervisor + IWDG
 *
 * WatchdogTask refreshes the IWDG every 2 s, but only if every task is OK:
 *   - waiting on its normal event (wdt_wait), or
 *   - working and has called wdt_kick() within its time limit.
 * If a task gets stuck (e.g. in an I2C or WiFi call), the IWDG resets the board.
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

typedef enum {
  WDT_STATE = 0,
  WDT_BUTTON,
  WDT_MONITOR,
  WDT_WIFI,
  WDT_ENV,
  WDT_NFC,
  WDT_COUNT
} WdtId_t;

#define WDT_IWDG_TIMEOUT_MS   8000    /* LSI/64, reload 4000 */
#define WDT_CHECK_MS          2000    /* supervisor period */

#define STACK_WDT             256     /* words */
#define PRIO_WDT              (tskIDLE_PRIORITY + 5)   /* above all watched tasks */

#define WDT_TEST_COMMAND      1       /* 1 = "HANG" phone command for the demo */

void        wdt_capture_reset_cause(void);   /* call at the start of main() */
const char *wdt_reset_cause(void);
int         wdt_reset_was_watchdog(void);

void wdt_kick(WdtId_t id);   /* task is alive and working */
void wdt_wait(WdtId_t id);   /* task is about to block on an event */
void wdt_stop(WdtId_t id);   /* task is being deleted */

void WatchdogTask(void *arg);

extern TaskHandle_t wdtTaskHandle;

#endif /* WATCHDOG_H */
