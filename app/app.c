/**
  * @file    app.c
  * @brief   Main application: 3-channel CAN logger to a raw .bin file on SD.
  *
  * Data flow (all receive work is interrupt driven):
  *     FDCAN message RAM (RX FIFO 0, 3 slots on G4) --ISR drain--> software
  *     ping-pong buffer (2 x 640 records) --main loop--> raw .bin on SD.
  *
  * The G4 FDCAN RX FIFO 0 is silicon-fixed at 3 elements, far too small to
  * ride out an SD flush (~10-20 ms). So the small HW FIFO is treated as a
  * staging area only: every RX FIFO 0 interrupt (FDCANx_IT0) drains all
  * pending frames straight into the 1024-frame software ping-pong buffer.
  * The main loop never touches the HW FIFO; it only flushes full halves to
  * the card in one f_write() (raw packed records; the bulk streams as
  * multi-sector CMD25 writes, FatFs merges the non-aligned head/tail through
  * its 512 B per-file window). f_sync() runs once every SD_SYNC_EVERY flushes
  * instead of after every one - the sync cost dominated the flush time.
  * While the main loop is blocked inside the flush, the ISR keeps filling the
  * other half, so up to one whole half (640 records) of burst traffic is
  * absorbed during every flush.
  *
  * Software buffer contract (the ping-pong):
  *   - capacity   2 * PP_FRAMES = 1280 records of sizeof(CanLogRecord)=79 B
  *   - element    CanLogRecord (see app.h)
  *   - producer   RX FIFO 0 ISRs (FDCAN1/2/3_IT0, all priority 0,0) -- they
  *                can never preempt each other, so the single shared
  *                s_pp_half/s_pp_cnt/s_half_full[] machine is atomic and
  *                needs no critical section
  *   - consumer   app_loop() (thread mode), flushes halves marked full
  *   - overflow   drop-newest + count in s_loss_total
  *   - durability f_sync every SD_SYNC_EVERY flushes: the last few halves
  *                (4 x 50560 B ~= 198 KiB) may be lost on a power cut
  *
  * The SD card is a single fat file CANLOG.BIN re-created at every boot
  * (f_unlink + f_open FA_CREATE_ALWAYS) - no file numbering. No firmware
  * filter table is needed: the accept-all global filter into RX FIFO 0.
  *
  * Concurrency: foreground consumer + ISR producer, single main thread, no
  * allocation. FIL/FATFS/records/ping-pong are static (main stack is 1 KiB).
  */

#include "app.h"

#include "main.h"          /* hfdcan1..3, LED pins, HAL                */
#include "sd_card.h"       /* Sd_StatusText / Sd_LastStatus for errors */
#include "uart.h"          /* non-blocking debug UART                  */
#include "ff.h"            /* FatFs                                   */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

#define LOG_DRIVE        "0:"
#define LOG_PATH         "0:/CANLOG.BIN"

#define CAN_BUS_COUNT    3U
#define PP_HALVES        2U
#define PP_FRAMES        640U      /* records per half                     */
#define SD_SYNC_EVERY    4U        /* f_sync cadence, in flushed halves    */

#define LED_PERIOD_MS    500U      /* liveness heartbeat                   */
#define REPORT_PERIOD_MS 2000U     /* status line interval                 */
#define RECONNECT_MS     2000U     /* retry mount/open when SD unusable    */
#define ERR_LOG_GAP_MS   1000U     /* rate limit for error lines           */

/* Each flush is 640 * 79 = 50560 B = 98 whole sectors + a 384 B tail. The
   tail (and the head of every flush after the first, because the file offset
   is no longer sector aligned) is merged by FatFs through its per-file 512 B
   window, so the bulk still streams as multi-sector CMD25 writes. */
_Static_assert(sizeof(CanLogRecord) == 79U,
               "CanLogRecord layout changed; check the .bin format");

/* FDCAN DLC code (0..15) -> payload byte count. */
static const uint8_t s_dlc_bytes[16] =
    { 0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U };

/* ------------------------------------------------------------------------- */
/* State                                                                     */
/* ------------------------------------------------------------------------- */

/* FDCAN handles are defined in main.c. */
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

/* CAN controllers, in bus order. */
static FDCAN_HandleTypeDef *const s_can[CAN_BUS_COUNT] =
    { &hfdcan1, &hfdcan2, &hfdcan3 };

/* Ping-pong producer/consumer state. Shared with the RX ISRs: producer-only
   per ISR (same priority on all three IT0 lines), consumer is app_loop(). */
static CanLogRecord s_half[PP_HALVES][PP_FRAMES];
static volatile uint32_t s_pp_half;    /* half the ISR is filling (0/1)      */
static volatile uint32_t s_pp_cnt;     /* records in the filling half        */
static volatile uint32_t s_half_full[PP_HALVES]; /* 1 = awaiting main flush  */

static FATFS s_fs;
static FIL   s_fil;
static volatile bool s_log_open;  /* read by RX ISRs, written by thread mode */
static uint32_t s_reopen_at;      /* next mount/open attempt               */

/* Statistics. Written by the RX ISRs (volatile), read by the report. */
static volatile uint32_t s_frame_total;   /* frames accepted into the log   */
static volatile uint32_t s_bus_fr[CAN_BUS_COUNT]; /* frames seen, per bus    */
static volatile uint32_t s_loss_total;    /* HW overrun + SW drops           */
static uint32_t s_bus_fr_prev[CAN_BUS_COUNT]; /* per-bus snapshot, per report */
static uint32_t s_byte_total;     /* bytes written to the card (consumer)   */
static uint32_t s_write_errors;   /* consumer only                          */
static uint32_t s_flush_count;    /* halves flushed, for the sync cadence   */
static uint32_t s_last_err_log;
static uint32_t s_next_led;
static uint32_t s_next_report;

/* ------------------------------------------------------------------------- */
/* CAN                                                                       */
/* ------------------------------------------------------------------------- */

/* Bring one FDCAN up with the accept-all global filter into RX FIFO 0, start
   it, and arm the RX FIFO 0 new-message/lost interrupts on the IT0 line.
   Returns true on success. No firmware filter table is needed. */
static bool app_can_start(FDCAN_HandleTypeDef *h)
{
    IRQn_Type it0;

    if (h == &hfdcan1)
    {
        it0 = FDCAN1_IT0_IRQn;
    }
    else if (h == &hfdcan2)
    {
        it0 = FDCAN2_IT0_IRQn;
    }
    else
    {
        it0 = FDCAN3_IT0_IRQn;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(h,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_FILTER_REMOTE,
                                     FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        return false;
    }

    if (HAL_FDCAN_Start(h) != HAL_OK)
    {
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(h,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                       FDCAN_IT_RX_FIFO0_MESSAGE_LOST,
                                       0U) != HAL_OK)
    {
        return false;
    }

    /* All three IT0 lines at the same priority (0,0) so no FDCAN ISR ever
       preempts another -> the shared producer state stays single-writer. */
    HAL_NVIC_SetPriority(it0, 0, 0);
    HAL_NVIC_EnableIRQ(it0);

    return true;
}

/* RX FIFO 0 ISR entry. Drains every pending frame from the HW FIFO (3 slots)
   into the software ping-pong. Flags were already cleared by
   HAL_FDCAN_IRQHandler before this callback runs. */
static uint32_t app_bus_of(FDCAN_HandleTypeDef *h)
{
    uint32_t i;

    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        if (s_can[i] == h)
        {
            return i;
        }
    }
    return CAN_BUS_COUNT;
}

/* ISR-side producer: append one received frame to the filling half, flipping
   halves at PP_FRAMES. Drops (drop-newest) + counts when both halves are
   full. Runs only in FDCAN IT0 ISR context (priority 0,0 on all buses). */
static void app_rx_isr_append(uint32_t bus_idx,
                              const FDCAN_RxHeaderTypeDef *hdr,
                              const uint8_t *data)
{
    uint32_t h = s_pp_half;

    /* Active half waiting for the main loop flush: hop to the other half. */
    if (s_half_full[h] != 0U)
    {
        uint32_t o = h ^ 1U;

        if (s_half_full[o] != 0U)   /* both full: drop + count */
        {
            s_loss_total++;
            return;
        }
        h         = o;
        s_pp_half = h;
        s_pp_cnt  = 0U;
    }

    /* Logger paused (SD error / not yet mounted): discard, keep draining. */
    if (!s_log_open)
    {
        return;
    }

    {
        CanLogRecord *rec = &s_half[h][s_pp_cnt];

        rec->timestamp_us = (uint64_t)HAL_GetTick() * 1000ULL;
        rec->id           = hdr->Identifier;
        rec->dlc          = s_dlc_bytes[hdr->DataLength & 0x0FU];
        rec->bus_id       = (uint8_t)(bus_idx + 1U);
        memcpy(rec->data, data, 64U);
        rec->is_rtr       = (hdr->RxFrameType == FDCAN_REMOTE_FRAME) ? 1U : 0U;
    }

    s_frame_total++;
    s_bus_fr[bus_idx]++;
    s_pp_cnt++;

    if (s_pp_cnt >= PP_FRAMES)
    {
        s_half_full[h] = 1U;        /* main loop flushes this half */
        s_pp_half      = h ^ 1U;    /* keep filling the other half */
        s_pp_cnt       = 0U;
    }
}

/* Weak HAL hook -> strong override. Called by HAL_FDCAN_IRQHandler with the
   signaled Rx FIFO 0 events (RF0N new message, RF0L message lost). */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    uint32_t bus = app_bus_of(hfdcan);

    if (bus >= CAN_BUS_COUNT)
    {
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        s_loss_total++;             /* HW FIFO overrun event */
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
        {
            FDCAN_RxHeaderTypeDef hdr;
            uint8_t data[64U];

            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0,
                                       &hdr, data) == HAL_OK)
            {
                app_rx_isr_append(bus, &hdr, data);
            }
            else
            {
                break;
            }
        }
    }
}

/* FDCAN2/FDCAN3 IT0 are weak defaults in startup; provide the strong
   handlers here (app code, generated files untouched). If the .ioc is later
   regenerated with NVIC.FDCAN2/3_IT0 enabled, stm32g4xx_it.c will define
   these and the two definitions below must be removed. FDCAN1 IT0 is already
   handled in stm32g4xx_it.c. */
void FDCAN2_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan2);
}

void FDCAN3_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&hfdcan3);
}

/* ------------------------------------------------------------------------- */
/* SD logging                                                                */
/* ------------------------------------------------------------------------- */

/* Map an FRESULT to a short static text (no dependency on the test suites). */
static const char *app_fr_text(FRESULT fr)
{
    switch (fr)
    {
        case FR_OK:           return "ok";
        case FR_DISK_ERR:     return "disk err";
        case FR_INT_ERR:      return "fs internal err";
        case FR_NOT_READY:    return "drive not ready";
        case FR_NO_FILE:      return "no file";
        case FR_NO_PATH:      return "no path";
        case FR_INVALID_NAME: return "bad name";
        case FR_DENIED:       return "denied";
        case FR_EXIST:        return "exists";
        case FR_INVALID_OBJECT: return "invalid object";
        case FR_WRITE_PROTECTED: return "write protected";
        case FR_INVALID_DRIVE:   return "bad drive";
        case FR_NOT_ENABLED:     return "volume not mounted";
        case FR_NO_FILESYSTEM:   return "no filesystem";
        case FR_MKFS_ABORTED:    return "mkfs aborted";
        case FR_TIMEOUT:         return "timeout";
        case FR_LOCKED:          return "locked";
        case FR_NOT_ENOUGH_CORE: return "no core";
        case FR_TOO_MANY_OPEN_FILES: return "too many open";
        case FR_INVALID_PARAMETER:   return "bad param";
        default:                   return "?";
    }
}

/* Get the SD card usable again: (re)mount the volume and open CANLOG.BIN.
   fresh == true (boot) also deletes the previous log so every boot starts
   with a single empty file; fresh == false keeps whatever survives an error
   reconnect. Resets the ping-pong before s_log_open goes true so a racing
   RX ISR never writes into a stale half. */
static void app_sd_open(bool fresh)
{
    FRESULT fr;

    if (s_log_open)
    {
        return;
    }

    fr = f_mount(&s_fs, LOG_DRIVE, 1);
    if (fr != FR_OK)
    {
        if ((HAL_GetTick() - s_last_err_log) >= ERR_LOG_GAP_MS)
        {
            s_last_err_log = HAL_GetTick();
            UART_Printf("[APP] mount %s failed: %s (sd %s)\r\n",
                        LOG_DRIVE, app_fr_text(fr),
                        Sd_StatusText(Sd_LastStatus()));
        }
        s_reopen_at = HAL_GetTick() + RECONNECT_MS;
        return;
    }

    if (fresh)
    {
        (void)f_unlink(LOG_PATH);   /* ignore FR_NO_FILE: fresh file per boot */
    }

    fr = f_open(&s_fil, LOG_PATH, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK)
    {
        UART_Printf("[APP] open %s failed: %s (sd %s)\r\n",
                    LOG_PATH, app_fr_text(fr), Sd_StatusText(Sd_LastStatus()));
        s_reopen_at = HAL_GetTick() + RECONNECT_MS;
        return;
    }

    /* Re-arm the ping-pong BEFORE exposing s_log_open to the ISRs. */
    s_pp_half         = 0U;
    s_pp_cnt          = 0U;
    s_half_full[0]    = 0U;
    s_half_full[1]    = 0U;
    s_flush_count     = 0U;
    s_log_open        = true;
    UART_Printf("[APP] logging to %s\r\n", LOG_PATH);
}

/* Flush one full half to the card as one raw block, then f_sync() on the
   SD_SYNC_EVERY cadence so the data survives a power cut (the last few
   flushes, up to 198 KiB, may be lost). On any failure close the file and
   retry the mount/open on schedule. The half is dropped either way (keeps
   it simple); s_half_full[h] is cleared only after the flush so the ISR
   keeps clear of the half while f_write/f_sync is reading it. */
static void app_flush_half(uint32_t h)
{
    FRESULT fr;
    UINT    bw = 0U;
    const uint32_t bytes = PP_FRAMES * (uint32_t)sizeof(CanLogRecord);

    if (!s_log_open)
    {
        s_half_full[h] = 0U;
        return;
    }

    s_flush_count++;
    fr = f_write(&s_fil, (const void *)&s_half[h][0],
                 (UINT)bytes, &bw);
    if ((fr == FR_OK) && (bw == bytes) &&
        ((s_flush_count % SD_SYNC_EVERY) == 0U))
    {
        fr = f_sync(&s_fil);   /* durability checkpoint, not per flush */
    }

    if ((fr == FR_OK) && (bw == bytes))
    {
        s_byte_total += bw;
    }
    else
    {
        s_write_errors++;
        if ((HAL_GetTick() - s_last_err_log) >= ERR_LOG_GAP_MS)
        {
            s_last_err_log = HAL_GetTick();
            UART_Printf("[APP] SD write error %s, %lu/%lu B (sd %s)\r\n",
                        app_fr_text(fr), (unsigned long)bw,
                        (unsigned long)bytes,
                        Sd_StatusText(Sd_LastStatus()));
        }
        if (s_log_open)
        {
            (void)f_close(&s_fil);
            s_log_open = false;
        }
        s_reopen_at = HAL_GetTick() + RECONNECT_MS;
    }

    s_half_full[h] = 0U;   /* half is free for the ISR again */
}

/* ------------------------------------------------------------------------- */
/* Public interface                                                          */
/* ------------------------------------------------------------------------- */

void app_init(void)
{
    uint32_t i;
    uint32_t now = HAL_GetTick();

    s_next_led    = now + LED_PERIOD_MS;
    s_next_report = now + REPORT_PERIOD_MS;
    s_pp_half     = 0U;
    s_pp_cnt      = 0U;
    s_half_full[0] = 0U;
    s_half_full[1] = 0U;

    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        if (app_can_start(s_can[i]))
        {
            UART_Printf("[APP] FDCAN%lu started\r\n", (unsigned long)(i + 1U));
        }
        else
        {
            UART_Printf("[APP] FDCAN%lu start FAILED\r\n",
                        (unsigned long)(i + 1U));
        }
    }

    /* Deletes the previous CANLOG.BIN (single file, no numbering). */
    app_sd_open(true);
}

void app_loop(void)
{
    uint32_t h;
    uint32_t now = HAL_GetTick();

    /* 1. Flush full halves; the RX ISRs keep filling the other half the whole
       time, so burst traffic during the block is absorbed by the software
       buffer instead of the 3-slot HW FIFO. */
    for (h = 0U; h < PP_HALVES; h++)
    {
        if (s_half_full[h] != 0U)
        {
            app_flush_half(h);
        }
    }

    /* 2. SD card behind: retry mount/open on schedule. */
    if (!s_log_open && ((int32_t)(now - s_reopen_at) >= 0))
    {
        app_sd_open(false);
    }

    /* 3. Liveness heartbeat by deadline, never a blocking delay. */
    if ((int32_t)(now - s_next_led) >= 0)
    {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        s_next_led = now + LED_PERIOD_MS;
    }

    /* 4. One status line per interval, with per-bus diagnostics: frames seen
       from the wire, the frame rate in the last report window (fr/s) and the
       controller state (o=ok, w=error warning, p=error passive, O=bus-off).
       Everything 0 + 'o' for ever = no traffic is reaching the pins; a
       climbing error state = the bus is live but the bit timing/wiring does
       not decode it. */
    if ((int32_t)(now - s_next_report) >= 0)
    {
        static bool traffic_hint_sent;
        uint32_t rate_sum = 0U;
        uint32_t b;

        s_next_report = now + REPORT_PERIOD_MS;

        UART_Printf("[APP] %lu fr %lu B | loss %lu | err %lu",
                    (unsigned long)s_frame_total,
                    (unsigned long)s_byte_total,
                    (unsigned long)s_loss_total,
                    (unsigned long)s_write_errors);

        for (b = 0U; b < CAN_BUS_COUNT; b++)
        {
            FDCAN_ProtocolStatusTypeDef ps;
            uint32_t rate;
            char st = 'o';

            /* Frames received in this report window, normalized to fr/s. */
            rate = (s_bus_fr[b] - s_bus_fr_prev[b]) * 1000U / REPORT_PERIOD_MS;
            rate_sum += rate;
            s_bus_fr_prev[b] = s_bus_fr[b];

            if (HAL_FDCAN_GetProtocolStatus(s_can[b], &ps) == HAL_OK)
            {
                if (ps.BusOff != 0U)
                {
                    st = 'O';
                }
                else if (ps.ErrorPassive != 0U)
                {
                    st = 'p';
                }
                else if (ps.Warning != 0U)
                {
                    st = 'w';
                }
            }
            UART_Printf(" | b%lu %lu fr | %lu fr/s %c",
                        (unsigned long)(b + 1U),
                        (unsigned long)s_bus_fr[b],
                        (unsigned long)rate, st);
        }
        UART_Printf(" | sum %lu fr/s\r\n", (unsigned long)rate_sum);

        if (!traffic_hint_sent && (s_frame_total == 0U))
        {
            traffic_hint_sent = true;
            UART_Printf("[APP] hint: 0 frames received - check transceivers, "
                        "wiring and that a node is transmitting\r\n");
        }
    }
}