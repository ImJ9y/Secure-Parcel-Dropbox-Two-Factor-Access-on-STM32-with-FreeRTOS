/**
  ******************************************************************************
  * @file    es_wifi_conf.h
  * @brief   es-wifi driver configuration for ECEN 501 Project 2
  *          (B-L475E-IOT01A1: Inventek ISM43362 WiFi module on SPI3).
  *
  *          Based on ST's es_wifi_conf_template.h. Settings changed for this
  *          board: SPI interface (not UART), interrupt priority, no RTOS locks.
  ******************************************************************************
  */
#ifndef ES_WIFI_CONF_H
#define ES_WIFI_CONF_H

#ifdef __cplusplus
 extern "C" {
#endif

/* ---------- Buffer and string sizes ---------- */
#define ES_WIFI_MAX_SSID_NAME_SIZE      32
#define ES_WIFI_MAX_PSWD_NAME_SIZE      32

#define ES_WIFI_PRODUCT_ID_SIZE         32
#define ES_WIFI_PRODUCT_NAME_SIZE       32
#define ES_WIFI_FW_REV_SIZE             24
#define ES_WIFI_API_REV_SIZE            16
#define ES_WIFI_STACK_REV_SIZE          16
#define ES_WIFI_RTOS_REV_SIZE           16

#define ES_WIFI_DATA_SIZE               1400   /* command/response buffer */
#define ES_WIFI_MAX_DETECTED_AP         10

/* Default timeout for one module command, in ms */
#define ES_WIFI_TIMEOUT                 30000

/* ---------- Optional features ---------- */
#define ES_WIFI_USE_PING                1
#define ES_WIFI_USE_AWS                 0
#define ES_WIFI_USE_FIRMWAREUPDATE      0
#define ES_WIFI_USE_WPS                 0

/* ---------- Interface: on this board the module is wired to SPI3 ---------- */
#define ES_WIFI_USE_SPI                 1
#define ES_WIFI_USE_UART                0

/* NVIC priority for the module's data-ready line (EXTI1) and SPI3.
   5 = the highest priority still allowed to call FreeRTOS functions. */
#define SPI_INTERFACE_PRIO              5

/* ---------- Locking ----------
   Only WiFiTask calls the WiFi driver, so no RTOS locks are needed.
   WIFI_USE_CMSIS_OS stays undefined and SEM_WAIT stays undefined, so the
   driver uses its plain (non-RTOS) wait loops. */
#define LOCK_WIFI()
#define UNLOCK_WIFI()
#define LOCK_SPI()
#define UNLOCK_SPI()
#define SEM_SIGNAL(a)

#ifdef __cplusplus
}
#endif

#endif /* ES_WIFI_CONF_H */
