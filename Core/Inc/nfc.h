/*
 * nfc.h - NFC authentication with the on-board M24SR64-Y dynamic tag.
 *
 * In PACKAGE_STORED the owner writes an NDEF Text record containing
 * NFC_PASSWORD to the tag with a phone (e.g. the "NFC Tools" app).
 * NfcTask reads the record over I2C2, erases the tag, and reports the
 * result to main.c through the App_Nfc* hooks below.
 */
#ifndef NFC_H
#define NFC_H

#include "FreeRTOS.h"
#include "semphr.h"

/* Secret the phone must write as a Text record. Can be overridden by
 * defining NFC_PASSWORD before this header is included (e.g. -D flag). */
#ifndef NFC_PASSWORD
#define NFC_PASSWORD          "password123"
#endif

/* ---- Implemented in nfc.c ---- */
void NfcTask(void *arg);      /* create with xTaskCreate; woken by the GPO (PE4) EXTI */

/* ---- Provided by main.c ---- */
extern SemaphoreHandle_t i2cMutex;           /* I2C2 is shared with the ToF and HTS221 */
void log_printf(const char *fmt, ...);
int  App_NfcArmed(void);                     /* non-zero while in PACKAGE_STORED       */
void App_NfcPasswordOk(void);                /* correct password: start retrieval scan */
void App_NfcPasswordBad(void);               /* wrong data written: authentication fail */

#endif /* NFC_H */
