/*
 * nfc.c - NFC authentication with the on-board M24SR64-Y dynamic tag.
 *
 * How it works
 *   1. At start-up the tag's GPO pin (PE4) is configured to go LOW while a
 *      phone has an RF session open, and to stay high-impedance during our
 *      own I2C sessions. The tag is erased so no old data is left on it.
 *   2. A phone tap pulls PE4 low -> EXTI4 -> HAL_GPIO_EXTI_Callback (main.c)
 *      notifies NfcTask.
 *   3. NfcTask waits until the phone releases the tag (PE4 back high), then
 *      reads the NDEF message over I2C2 while holding i2cMutex.
 *   4. Any data found is erased, so the password never stays on the tag.
 *   5. Result: empty tag (phone only read it) -> ignored;
 *              Text record == NFC_PASSWORD     -> App_NfcPasswordOk();
 *              anything else                   -> App_NfcPasswordBad().
 *      Outside PACKAGE_STORED the result is logged and ignored.
 *
 * Notes on the ST driver
 *   - nfc_config.h must select M24SR_I2C_GPO_POLLING. In interrupt mode the
 *     driver spins on a flag that only M24SR_GPO_Callback() sets.
 *   - NFC_IO_Init() (called by M24SR_Init(), which the wrapper also calls
 *     after a failed session request) turns PE4 into a plain input, so the
 *     EXTI is re-armed after every tag access.
 *   - TT4_ReadNDEF() trusts the length stored on the tag and can overflow its
 *     buffer, so this file reads the NDEF file itself with a bounds check.
 */
#include <string.h>

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "stm32l475e_iot01.h"   /* M24SR_I2C_ADDR */
#include "m24sr_wrapper.h"      /* NFC_TT4_* and M24SR_* */
#include "nfc.h"
#include "watchdog.h"           /* wdt_kick / wdt_wait / wdt_stop */

extern TaskHandle_t nfcTaskHandle;   /* main.c */

/* ---------- Timing ---------- */
#define NFC_START_DELAY_MS    500     /* let the other tasks start first           */
#define NFC_INIT_RETRY        3       /* extra init attempts after the first       */
#define NFC_INIT_RETRY_MS     1000
#define NFC_MUTEX_WAIT_MS     2000    /* a ToF read holds the bus for < 100 ms     */
#define NFC_POLL_MS           50      /* GPO polling while the phone is present    */
#define NFC_RELEASE_HINT_MS   3000    /* ask the user to remove the phone after    */
#define NFC_RELEASE_MAX_MS    30000   /* give up waiting and try to read anyway    */
#define NFC_SETTLE_MS         100     /* after the RF session closes               */
#define NFC_READ_TRIES        3
#define NFC_READ_RETRY_MS     300

/* ---------- M24SR system file: GPO byte at offset 0x0004 ----------
 * bits 6:4 = GPO purpose during an RF session, bits 2:0 = during I2C.
 * Values match the private M24SR_GPO_MGMT enum in m24sr.c. */
#define GPO_SYSFILE_OFFSET    0x0004
#define GPO_HIGH_IMPEDANCE    0x00
#define GPO_SESSION_OPENED    0x01
#define GPO_PURPOSE_MASK      0x77
#define GPO_WANTED            ((GPO_SESSION_OPENED << 4) | GPO_HIGH_IMPEDANCE)

/* ---------- NDEF record header ---------- */
#define NDEF_FLAG_ME          0x40    /* message end            */
#define NDEF_FLAG_SR          0x10    /* short record (1-byte payload length) */
#define NDEF_FLAG_IL          0x08    /* ID length field present */
#define NDEF_TNF_MASK         0x07
#define NDEF_TNF_WELL_KNOWN   0x01
#define NDEF_TEXT_UTF16       0x80    /* Text record status byte */
#define NDEF_TEXT_LANG_MASK   0x3F

#define NFC_MSG_MAX           128     /* longest NDEF message we accept */

typedef enum {
  NFC_RD_OK = 0,
  NFC_RD_EMPTY,
  NFC_RD_TOO_LONG,
  NFC_RD_ERROR
} NfcRead_t;

typedef enum {
  NFC_TAG_EMPTY = 0,      /* nothing written: phone only read the tag */
  NFC_TAG_PASSWORD_OK,
  NFC_TAG_PASSWORD_BAD,
  NFC_TAG_ERROR           /* I2C / session failure */
} NfcResult_t;

static uint16_t ndefFileId = 0x0001;           /* replaced by the CC file value */
static uint8_t  ndefMsg[NFC_MSG_MAX];           /* only touched by NfcTask      */

/* ---------- PE4: falling edge = phone opened an RF session ---------- */
static void nfc_gpo_irq_enable(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Pin  = NFC_GPO_Pin;
  gpio.Mode = GPIO_MODE_IT_FALLING;
  gpio.Pull = GPIO_PULLUP;            /* GPO is open drain */
  HAL_GPIO_Init(NFC_GPO_GPIO_Port, &gpio);
}

/* ---------- Open / close the NDEF file over I2C ---------- */
static int nfc_open_ndef(void)
{
  if (NFC_TT4_OpenNDEFSession(ndefFileId, NFC_TT4_ASK_FOR_SESSION) == SUCCESS)
  {
    return 1;
  }
  /* The wrapper can fail after the session was granted (select failed):
   * release it so the next GetSession is not refused. */
  M24SR_Deselect(M24SR_I2C_ADDR);
  return 0;
}

static void nfc_close_ndef(void)
{
  NFC_TT4_CloseNDEFSession(ndefFileId);
}

/* ---------- Program the GPO byte if it is not already what we need ----------
 * Written to EEPROM only when it differs, so normal boots cause no writes. */
static int nfc_config_gpo(void)
{
  uint8_t  cfg = 0;
  uint8_t  pwd[16] = {0};                      /* factory default I2C password */
  uint16_t status = 0;
  int      tries = 5;
  int      ok = 0;

  do
  {
    status = M24SR_GetSession(M24SR_I2C_ADDR);
  } while ((status != M24SR_ACTION_COMPLETED) && (--tries > 0));

  if (status != M24SR_ACTION_COMPLETED)
  {
    return 0;
  }

  if ((M24SR_SelectApplication(M24SR_I2C_ADDR) == M24SR_ACTION_COMPLETED) &&
      (M24SR_SelectSystemfile(M24SR_I2C_ADDR) == M24SR_ACTION_COMPLETED) &&
      (M24SR_ReadBinary(M24SR_I2C_ADDR, GPO_SYSFILE_OFFSET, 1, &cfg) == M24SR_ACTION_COMPLETED))
  {
    if ((cfg & GPO_PURPOSE_MASK) == GPO_WANTED)
    {
      ok = 1;
    }
    else
    {
      uint8_t newCfg = (uint8_t)((cfg & (uint8_t)~GPO_PURPOSE_MASK) | GPO_WANTED);

      log_printf("NFC: GPO config 0x%02X -> 0x%02X\n", cfg, newCfg);
      ok = (M24SR_Verify(M24SR_I2C_ADDR, M24SR_I2C_PWD, sizeof(pwd), pwd) == M24SR_ACTION_COMPLETED) &&
           (M24SR_UpdateBinary(M24SR_I2C_ADDR, GPO_SYSFILE_OFFSET, 1, &newCfg) == M24SR_ACTION_COMPLETED);
    }
  }

  M24SR_Deselect(M24SR_I2C_ADDR);
  return ok;
}

/* ---------- Read the NDEF message (without the 2-byte NLEN) into buf ---------- */
static NfcRead_t nfc_read_ndef(uint8_t *buf, uint16_t bufSize, uint16_t *msgLen)
{
  uint8_t   nlenBytes[2];
  uint16_t  nlen;
  NfcRead_t result = NFC_RD_ERROR;

  if (!nfc_open_ndef())
  {
    return NFC_RD_ERROR;
  }

  if (NFC_TT4_ReadData(0, 2, nlenBytes) == NFC_TT4_ACTION_COMPLETED)
  {
    nlen = (uint16_t)((nlenBytes[0] << 8) | nlenBytes[1]);

    if (nlen == 0)
    {
      result = NFC_RD_EMPTY;
    }
    else if (nlen > bufSize)
    {
      result = NFC_RD_TOO_LONG;
    }
    else if (NFC_TT4_ReadData(2, nlen, buf) == NFC_TT4_ACTION_COMPLETED)
    {
      *msgLen = nlen;
      result  = NFC_RD_OK;
    }
  }

  nfc_close_ndef();
  return result;
}

/* ---------- Erase the tag: NLEN = 0 is an empty NDEF message ---------- */
static int nfc_clear_ndef(void)
{
  uint8_t zero[2] = {0, 0};
  int     ok;

  if (!nfc_open_ndef())
  {
    return 0;
  }
  ok = (NFC_TT4_WriteData(0, sizeof(zero), zero) == NFC_TT4_ACTION_COMPLETED);
  nfc_close_ndef();
  return ok;
}

/* ---------- Find the first UTF-8 Text record in an NDEF message ----------
 * Every length is checked against the message size before it is used. */
static int nfc_find_text(const uint8_t *msg, uint16_t len,
                         const uint8_t **text, uint16_t *textLen)
{
  uint32_t pos = 0;

  while (pos < len)
  {
    uint8_t  hdr = msg[pos++];
    uint8_t  typeLen;
    uint8_t  idLen = 0;
    uint32_t payLen;

    if (pos >= len) return 0;
    typeLen = msg[pos++];

    if (hdr & NDEF_FLAG_SR)
    {
      if (pos + 1 > len) return 0;
      payLen = msg[pos++];
    }
    else
    {
      if (pos + 4 > len) return 0;
      payLen = ((uint32_t)msg[pos] << 24) | ((uint32_t)msg[pos + 1] << 16) |
               ((uint32_t)msg[pos + 2] << 8) | (uint32_t)msg[pos + 3];
      pos += 4;
    }

    if (hdr & NDEF_FLAG_IL)
    {
      if (pos + 1 > len) return 0;
      idLen = msg[pos++];
    }

    if ((uint64_t)pos + typeLen + idLen + payLen > len) return 0;

    const uint8_t *type    = &msg[pos];
    const uint8_t *payload = &msg[pos + typeLen + idLen];

    if (((hdr & NDEF_TNF_MASK) == NDEF_TNF_WELL_KNOWN) &&
        (typeLen == 1) && (type[0] == 'T') && (payLen >= 1))
    {
      uint8_t status  = payload[0];
      uint8_t langLen = status & NDEF_TEXT_LANG_MASK;

      if (((status & NDEF_TEXT_UTF16) == 0) && (1u + langLen <= payLen))
      {
        *text    = payload + 1 + langLen;      /* skip status byte + "en" etc. */
        *textLen = (uint16_t)(payLen - 1 - langLen);
        return 1;
      }
    }

    pos += typeLen + idLen + payLen;
    if (hdr & NDEF_FLAG_ME) break;
  }
  return 0;
}

/* ---------- Bring up the tag (caller holds i2cMutex) ---------- */
static int nfc_tag_init(void)
{
  uint8_t  cc[15];
  uint16_t len = 0;

  if (NFC_TT4_Initialization(cc, sizeof(cc)) != SUCCESS)
  {
    log_printf("NFC: tag not responding\n");
    return 0;
  }
  ndefFileId = (uint16_t)((cc[9] << 8) | cc[10]);

  if (!nfc_config_gpo())
  {
    log_printf("NFC: could not configure the GPO pin\n");
    return 0;
  }

  /* Start from an empty tag (removes ST's demo URL or a stale password) */
  NfcRead_t r = nfc_read_ndef(ndefMsg, sizeof(ndefMsg), &len);
  if ((r == NFC_RD_OK) || (r == NFC_RD_TOO_LONG))
  {
    if (!nfc_clear_ndef())
    {
      log_printf("NFC: could not erase old tag contents\n");
    }
  }
  return 1;
}

/* ---------- Wait for the phone to close its RF session (PE4 high) ---------- */
static void nfc_wait_rf_release(void)
{
  TickType_t start = xTaskGetTickCount();
  int        hinted = 0;

  while (HAL_GPIO_ReadPin(NFC_GPO_GPIO_Port, NFC_GPO_Pin) == GPIO_PIN_RESET)
  {
    TickType_t held = xTaskGetTickCount() - start;

    if (!hinted && (held >= pdMS_TO_TICKS(NFC_RELEASE_HINT_MS)))
    {
      log_printf("NFC: remove the phone from the tag\n");
      hinted = 1;
    }
    if (held >= pdMS_TO_TICKS(NFC_RELEASE_MAX_MS))
    {
      log_printf("NFC: RF session still open, trying to read anyway\n");
      return;
    }
    wdt_kick(WDT_NFC);                        /* waiting up to 30 s here is normal */
    vTaskDelay(pdMS_TO_TICKS(NFC_POLL_MS));
  }
}

/* ---------- Read, judge and erase the tag (one attempt, takes i2cMutex) ---------- */
static NfcResult_t nfc_check_tag(void)
{
  NfcResult_t    result = NFC_TAG_ERROR;
  uint16_t       len = 0;
  const uint8_t *text = NULL;
  uint16_t       textLen = 0;

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(NFC_MUTEX_WAIT_MS)) != pdTRUE)
  {
    log_printf("NFC: I2C bus busy\n");
    return NFC_TAG_ERROR;
  }

  switch (nfc_read_ndef(ndefMsg, sizeof(ndefMsg), &len))
  {
    case NFC_RD_EMPTY:
      result = NFC_TAG_EMPTY;
      break;

    case NFC_RD_TOO_LONG:
      result = NFC_TAG_PASSWORD_BAD;
      break;

    case NFC_RD_OK:
      if (nfc_find_text(ndefMsg, len, &text, &textLen) &&
          (textLen == strlen(NFC_PASSWORD)) &&
          (memcmp(text, NFC_PASSWORD, textLen) == 0))
      {
        result = NFC_TAG_PASSWORD_OK;
      }
      else
      {
        result = NFC_TAG_PASSWORD_BAD;
      }
      break;

    default:
      result = NFC_TAG_ERROR;
      break;
  }

  /* Never leave written data (right or wrong) on the tag */
  if ((result == NFC_TAG_PASSWORD_OK) || (result == NFC_TAG_PASSWORD_BAD))
  {
    if (!nfc_clear_ndef())
    {
      log_printf("NFC: could not erase the tag\n");
    }
  }

  memset(ndefMsg, 0, sizeof(ndefMsg));        /* don't keep the secret in RAM */
  nfc_gpo_irq_enable();                       /* M24SR_Init may have disarmed PE4 */
  xSemaphoreGive(i2cMutex);
  return result;
}

/* ---------- NFC task ---------- */
void NfcTask(void *arg)
{
  int ok = 0;
  (void)arg;

  vTaskDelay(pdMS_TO_TICKS(NFC_START_DELAY_MS));
  log_printf("NFC: initializing tag...\n");

  for (int attempt = 0; (attempt <= NFC_INIT_RETRY) && !ok; attempt++)
  {
    wdt_kick(WDT_NFC);
    if (attempt > 0)
    {
      log_printf("NFC: init failed, retry %d/%d in %d ms\n",
                 attempt, NFC_INIT_RETRY, NFC_INIT_RETRY_MS);
      vTaskDelay(pdMS_TO_TICKS(NFC_INIT_RETRY_MS));
    }

    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(NFC_MUTEX_WAIT_MS)) == pdTRUE)
    {
      ok = nfc_tag_init();
      nfc_gpo_irq_enable();
      xSemaphoreGive(i2cMutex);
    }
  }

  if (!ok)
  {
    log_printf("NFC: init FAILED after %d retries\n", NFC_INIT_RETRY);
    wdt_stop(WDT_NFC);                        /* no tag: don't reset over it */
    nfcTaskHandle = NULL;                     /* ISR and MonitorTask skip it */
    vTaskDelete(NULL);                        /* stop this task only */
  }

  xTaskNotifyWait(0, 0xFFFFFFFFUL, NULL, 0);  /* drop edges seen during init */
  log_printf("NFC: ready, write a Text record to the tag to unlock\n");

  for (;;)
  {
    NfcResult_t result = NFC_TAG_ERROR;

    /* Sleep until the GPO interrupt reports an RF session */
    wdt_wait(WDT_NFC);
    xTaskNotifyWait(0, 0xFFFFFFFFUL, NULL, portMAX_DELAY);
    wdt_kick(WDT_NFC);
    log_printf("NFC: phone detected\n");

    for (int tryNo = 0; (tryNo < NFC_READ_TRIES) && (result == NFC_TAG_ERROR); tryNo++)
    {
      if (tryNo > 0)
      {
        vTaskDelay(pdMS_TO_TICKS(NFC_READ_RETRY_MS));
      }
      nfc_wait_rf_release();                  /* I2C is refused while RF is open */
      vTaskDelay(pdMS_TO_TICKS(NFC_SETTLE_MS));
      result = nfc_check_tag();
    }

    switch (result)
    {
      case NFC_TAG_EMPTY:
        log_printf("NFC: nothing written, ignored\n");
        break;

      case NFC_TAG_PASSWORD_OK:
        if (App_NfcArmed())
        {
          log_printf("NFC: password accepted\n");
          App_NfcPasswordOk();
        }
        else
        {
          log_printf("NFC: password ignored (box is not in PACKAGE_STORED)\n");
        }
        break;

      case NFC_TAG_PASSWORD_BAD:
        if (App_NfcArmed())
        {
          log_printf("NFC: wrong password\n");
          App_NfcPasswordBad();
        }
        else
        {
          log_printf("NFC: data ignored (box is not in PACKAGE_STORED)\n");
        }
        break;

      default:
        log_printf("NFC: could not read the tag\n");
        break;
    }
  }
}
