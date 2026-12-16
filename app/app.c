/**
  * @file    app.c
  * @brief   Button-controlled 3-channel CAN logger with a 4-state LED.
  *
  * Modes (LED on PA5) and what each one brings up:
  *   standby  enabled FDCAN channels have RX FIFO 0 ISR armed and draining,
  *            but records are discarded (dummy consumer). Listen-only is
  *            the safe default; SD is not mounted.                  -> LED off
  *   idle     SD brought up + volume mounted + a fresh numbered LOGnnnnn.BIN
  *            open, ready for data, but no frame seen for 2 s.      -> LED 1 Hz
  *   running  same as idle while frames are arriving.               -> LED 8 Hz
  *   error    SD bring-up/mount/open/write/sync failed: log closed and
  *            volume unmounted; retried every RECONNECT_MS and on
  *            button press.                                          -> LED solid
  *
  * Nothing starts logging by itself: app_init() arms the FDCAN receivers in
  * standby (dummy consumer) and the button (PC13, rising edge, EXTI13)
  * toggles standby <-> logging. In the error mode the button retries at
  * once. The EXTI ISR only latches a wake hint; debouncing and the 1 s long
  * press run in app_loop() (thread mode), so a short tap, bounce or noise
  * never triggers anything.
  *
  * Data flow while logging:
  *   FDCAN RX FIFO 0 (3 HW slots) --ISR drain--> software ping-pong buffer
  *   (2 x 51,200-byte halves) --main loop--> multi-block writes (CMD25) to a
  *   fresh 0:/LOGnnnnn.BIN on FAT32. Each button start opens
  *   the next unused number (FA_CREATE_NEW): sessions are never overwritten
  *   and never appended into one file. When the bus has been quiet for
  *   IDLE_FLUSH_MS (2 s), whatever is still buffered in RAM is pushed to the
  *   card and synced, so a quiet session never keeps data in RAM only - a
  *   stop or power cut at most loses the last ~2 s of records.
  *
  * Timestamps: every FDCAN runs with its internal 16-bit timestamp counter
  * enabled. One tick is one nominal bit time (2 us at 500 kbit/s), so the
  * capture at start-of-frame is far finer than the SysTick millisecond. The
  * SysTick handler (app_tick_hook, see stm32g4xx_it.c) turns each counter
  * into a free-running microsecond timebase by accumulating its deltas. It
  * does not anchor to HAL_GetTick(): SysTick is the lowest-priority
  * exception, the FDCAN RX ISRs delay it, and a millisecond anchor drifts
  * against the counter enough to make reconstructed times jump backwards
  * under load. The RX ISR extends the accumulated base with the frame's
  * start-of-frame capture, shared by all three buses and free of any 16-bit
  * wrap tracking. The origin is latched at the button press
  * (s_ts_epoch_us), so recorded timestamps start at 0 for each session
  * rather than counting from boot, and no timestamp is produced in standby
  * (frames there are discarded).
  *
  * Ping-pong contract (producer = ISR, consumer = app_loop):
  *   - Capacity is 2 x 51,200 bytes. A record is 16 bytes of metadata plus
  *     its payload (24 bytes for an 8-byte classic CAN frame). Records never
  *     cross a half boundary; unused space at the end of a half is discarded.
  *   - A per-half byte watermark tracks prefixes already on the card: idle
  *     flushes append the fresh prefix and full-half flushes write only the
  *     remainder. Flush order is fixed by a PRIMASK snapshot.
  *   - All three FDCAN IT0 lines run at NVIC priority (0, 0) with BASEPRI
  *     untouched, so the producer can never be preempted by itself:
  *     single-writer state, no critical sections needed.
  *   - The FDCAN EXTI/button handlers run at the same priority and never
  *     touch this state.
  *   - Overflow policy: drop-newest + `loss` counter.
  *   - f_sync() every SD_SYNC_EVERY-th full flush, and after every idle
  *     flush: on power cut up to ~200 KiB of compact data may be unsynced
  *     while traffic is continuous; with the bus quiet, at most the last 2 s.
  *
  * On a stop the ISR is frozen first (s_log_open = false), then complete
  * halves and the partial tail are written, then the file is closed (f_close
  * performs the final sync) and the volume unmounted - so a stop always
  * leaves the card safe to remove.
  */

#include "app.h"
#include "main.h"

#include "ff.h"
#include "ff_gen_drv.h"
#include "sd_card.h"
#include "spi_dma.h"
#include "uart.h"
#include "can_settings.h"
#include "usb_cdc.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */

#define LOG_DRIVE       "0:"
#define LOG_DRV         0U
#define LOG_DIR         "0:/"
#define CONFIG_PATH     "0:/CANCFG.TXT"
#define CONFIG_TEXT_SIZE 1024U
#define USB_LINE_SIZE   128U
/* One file per logging session, named LOG + 5 digits + .BIN. Long file names
   are disabled (_USE_LFN 0, 8.3 only), so the base name is kept to exactly
   8 characters: LOG00000.BIN .. LOG99999.BIN. */
#define LOG_MAX_NO      99999U
#define LOG_NAME_LEN    16U   /* "0:/LOG99999.BIN" + NUL */

#define CAN_BUS_COUNT   3U    /* FDCAN1/2/3, bus_id = index + 1 */
#define PP_HALVES       2U    /* ping-pong halves */
#define PP_HALF_BYTES   51200U /* 100 sectors per half */
#define SD_SYNC_EVERY   4U    /* f_sync() every 4th flush; power-cut loss <= ~200 KiB */
#define LOG_HEADER_SIZE 16U
#define LOG_RECORD_HEADER_SIZE 16U

#define REPORT_PERIOD_MS       500U
#define RECONNECT_MS          2000U
#define ERR_LOG_GAP_MS        2000U
#define TRAFFIC_TIMEOUT_MS    2000U   /* leave RUNNING after this long without a frame */
#define IDLE_FLUSH_MS         2000U   /* quiet this long -> push partial data          */
#define BTN_DEBOUNCE_MS       20U    /* low must persist this long to abort a hold */
#define BTN_HOLD_MS           1000U  /* 1 s long press triggers the action         */
#define BTN_LOCKOUT_MS        300U   /* min gap between accepted presses            */
#define LED_IDLE_MS           500U    /* toggle period -> 1 Hz blink */
#define LED_RUNNING_MS        125U    /* toggle period -> 8 Hz blink */

/* FDCAN kernel clock (fdcan_ker_ck). From the .ioc: RCC.FDCANCLockSelection
   = PLL and RCC.FDCANFreq_Value = 80 MHz. One timestamp tick is one nominal
   bit time, so this clock plus the nominal timing gives the tick in ns. */
#define APP_FDCAN_KER_HZ      CAN_SETTINGS_FDCAN_KERNEL_CLOCK_HZ

_Static_assert((PP_HALF_BYTES % 512U) == 0U,
               "half capacity must be a whole number of SD sectors");
_Static_assert((PP_HALF_BYTES >= (LOG_RECORD_HEADER_SIZE + 64U)),
               "a half must fit the largest CAN FD record");

/* New captures start with this header. Record fields are little-endian:
   timestamp_us (8), id (4), dlc, bus_id, brs, flags, then `dlc` payload
   bytes for data frames (zero payload bytes for remote frames). */
static const uint8_t s_log_header[LOG_HEADER_SIZE] = {
    'C', 'A', 'N', 'L', 'O', 'G', 'V', '3',
    3U, 0U, LOG_HEADER_SIZE, 0U, 0U, 0U, 0U, 0U
};

/* 16 CAN DLC codes (0..15) -> payload byte count (CAN FD table). */
static const uint8_t s_dlc_bytes[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
};

/* FatFs glue driver registry (ff_gen_drv.c); the is_initialized flag is
   cleared before every mount so the next f_mount() runs a full SD bring-up
   (card may have been inserted/removed while the logger was in standby). */
extern Disk_drvTypeDef disk;

/* FDCAN handles are defined in main.c (not exported through main.h). */
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

/* --- FDCAN --- */
static FDCAN_HandleTypeDef *const s_can[CAN_BUS_COUNT] = { &hfdcan1, &hfdcan2, &hfdcan3 };
static Can_Settings s_settings;
static uint32_t s_ts_tick_ns[CAN_BUS_COUNT];   /* ns per FDCAN timestamp tick */
/* Free-running microsecond timebase. app_tick_hook() (SysTick) adds every
   counter delta to s_ts_base_us[]; s_ts_anchor_cnt[] is the counter value
   that s_ts_base_us[] corresponds to. The pair is published under PRIMASK and
   read by the FDCAN IT0 ISRs, which cannot be preempted by the lower-priority
   SysTick, so it is always consistent. Driving the timebase from the counter
   instead of HAL_GetTick() keeps it monotonic when the RX ISRs delay SysTick
   by hundreds of microseconds. */
static volatile uint64_t s_ts_base_us[CAN_BUS_COUNT];
static volatile uint16_t s_ts_anchor_cnt[CAN_BUS_COUNT];
static uint16_t s_ts_prev_cnt[CAN_BUS_COUNT];  /* SysTick hook only */
static uint32_t s_ts_rem_ns[CAN_BUS_COUNT];    /* sub-us remainder, hook only */
static volatile bool     s_tick_ready;
/* Session origin: record timestamps are relative to the moment logging
   started (button press), not to boot. Written in app_sd_start() before
   s_log_open is raised, read by the RX ISR while logging. */
static volatile uint64_t s_ts_epoch_us;

/* --- Mode (owned by app_loop; ISR only updates s_traffic_at) --- */
static App_Mode s_mode;

/* --- Button: EXTI ISR latches a hint, app_loop debounces a 1 s long press --- */
static volatile bool s_button_evt;
static uint8_t  s_btn_stage;         /* 0 armed, 1 holding, 2 prob. release, 3 accepted */
static uint32_t s_btn_hold_at;       /* tick the current press started              */
static uint32_t s_btn_low_at;        /* tick a low was first seen during a hold     */
static uint32_t s_btn_lockout;

/* --- Ping-pong (producer = FDCAN IT0 ISRs, consumer = app_loop) --- */
static uint8_t  s_half[PP_HALVES][PP_HALF_BYTES];
static volatile bool s_half_full[PP_HALVES];
static volatile uint32_t s_pp_half;
static volatile uint32_t s_half_used[PP_HALVES];
/* Bytes of each half already appended to the file (consumer-owned). The
   idle flush writes a prefix and advances this watermark; the full-half
   flush then only writes the remainder, so records are never written twice
   and the file stays one linear stream. */
static uint32_t s_pp_written[PP_HALVES];

/* --- Log file / mount (owned by app_loop; s_log_open gates the ISR) --- */
static FATFS    s_fs;
static FIL      s_fil;
static char     s_log_name[LOG_NAME_LEN];  /* current session file, "0:/LOGnnnnn.BIN" */
static volatile bool s_log_open;     /* ISR append enable (dummy consumer off) */
static bool     s_file_open;         /* s_fil holds an open object            */

/* --- Statistics (s_bus_fr/s_traffic_at also written by ISRs) --- */
static volatile uint32_t s_frame_total;
static volatile uint32_t s_bus_fr[CAN_BUS_COUNT];
static volatile uint32_t s_traffic_at;      /* tick of last appended frame, 0 = none */
static volatile uint32_t s_loss_ram;    /* ping-pong full: SD consumer too slow */
static volatile uint32_t s_loss_fifo;   /* HW RX-FIFO0 overrun: ISR fell behind */
static uint32_t s_loss_prev;            /* app_loop snapshots for drop notices   */
static uint32_t s_fifo_prev;
static uint32_t s_bus_fr_prev[CAN_BUS_COUNT];
static uint32_t s_byte_total;
static uint32_t s_write_errors;
static uint32_t s_flush_count;
static uint32_t s_reopen_at;
static uint32_t s_next_report;
static uint32_t s_last_report_at;
static uint32_t s_led_next;
static uint32_t s_last_err_log;
static char s_config_text[CONFIG_TEXT_SIZE];
static char s_usb_line[USB_LINE_SIZE];
static uint16_t s_usb_line_length;
static bool s_usb_line_overflow;

/* ------------------------------------------------------------------ */
/* Helpers                                                             */
/* ------------------------------------------------------------------ */

static uint32_t app_bus_of(const FDCAN_HandleTypeDef *h)
{
    uint32_t i;
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        if (s_can[i] == h)
        {
            return i;
        }
    }
    return 0U;
}

/* Nanoseconds per FDCAN hardware timestamp tick. One tick = (TCP+1) nominal
   bit times; TSCC.TCP is left at 0 (FDCAN_TIMESTAMP_PRESC_1), so one tick =
   NominalPrescaler * (1 + NTSEG1 + NTSEG2) time quanta, i.e. one bit time. */
static uint32_t app_ts_tick_ns(const FDCAN_HandleTypeDef *h)
{
    const uint64_t tq = (uint64_t)h->Init.NominalPrescaler *
                        (uint64_t)(1U + h->Init.NominalTimeSeg1 +
                                   h->Init.NominalTimeSeg2);
    return (uint32_t)((tq * 1000000000ULL) / APP_FDCAN_KER_HZ);
}

/* Current time on the same microsecond timebase the RX ISR uses, i.e.
   microseconds since boot. Only used to latch the session origin at the
   moment logging starts, so the recorded timestamps are session-relative. */
static uint64_t app_ts_now_us(uint32_t bus)
{
    uint64_t base_us;
    uint16_t anchor_cnt;
    uint32_t primask;
    int32_t dt;

    if (!s_tick_ready)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    base_us    = s_ts_base_us[bus];
    anchor_cnt = s_ts_anchor_cnt[bus];
    __set_PRIMASK(primask);

    dt = (int32_t)(int16_t)((uint16_t)HAL_FDCAN_GetTimestampCounter(s_can[bus]) -
                            anchor_cnt);
    if (dt < 0)
    {
        dt = 0;                         /* counter wrapped/behind: base is enough */
    }
    return base_us + (uint64_t)(((int64_t)dt * (int64_t)s_ts_tick_ns[bus]) / 1000);
}

static const char *app_mode_name(App_Mode m)
{
    switch (m)
    {
        case APP_MODE_IDLE:    return "idle";
        case APP_MODE_RUNNING: return "running";
        case APP_MODE_ERROR:   return "error";
        case APP_MODE_STANDBY: return "standby";
        default:               return "?";
    }
}

static void app_set_mode(App_Mode m)
{
    if (m == s_mode)
    {
        return;                         /* early out; called every loop pass */
    }
    s_mode = m;
    s_led_next = 0U;                    /* restart the LED phase */
    UART_Printf("[APP] mode -> %s\r\n", app_mode_name(m));
}

static const char *app_fr_text(FRESULT fr)
{
    switch (fr)
    {
        case FR_OK:             return "ok";
        case FR_DISK_ERR:       return "disk_err";
        case FR_INT_ERR:        return "int_err";
        case FR_NOT_READY:      return "not_ready";
        case FR_NO_FILE:        return "no_file";
        case FR_NO_PATH:        return "no_path";
        case FR_INVALID_NAME:   return "invalid_name";
        case FR_DENIED:         return "denied";
        case FR_EXIST:          return "exist";
        case FR_INVALID_OBJECT: return "invalid_object";
        case FR_WRITE_PROTECTED: return "write_protected";
        case FR_INVALID_DRIVE:  return "invalid_drive";
        case FR_NOT_ENABLED:    return "not_enabled";
        case FR_NO_FILESYSTEM:  return "no_filesystem";
        case FR_MKFS_ABORTED:   return "mkfs_aborted";
        case FR_TIMEOUT:        return "timeout";
        case FR_LOCKED:         return "locked";
        case FR_NOT_ENOUGH_CORE:return "no_core";
        case FR_TOO_MANY_OPEN_FILES: return "too_many_files";
        case FR_INVALID_PARAMETER: return "invalid_param";
        default:                return "unknown";
    }
}

/* CAN changes only happen while the logger is in standby. Pause the tick
   hook during peripheral reinitialization, then seed its counter-based
   timeline from each newly configured nominal bitrate. */
static bool app_settings_apply(const Can_Settings *settings)
{
    uint32_t i;
    bool was_ready = s_tick_ready;

    s_tick_ready = false;
    if (!can_settings_apply(settings))
    {
        for (i = 0U; i < CAN_BUS_COUNT; i++)
        {
            const uint16_t cnt =
                (uint16_t)HAL_FDCAN_GetTimestampCounter(s_can[i]);
            s_ts_tick_ns[i] = app_ts_tick_ns(s_can[i]);
            s_ts_base_us[i] = 0U;
            s_ts_prev_cnt[i] = cnt;
            s_ts_rem_ns[i] = 0U;
            s_ts_anchor_cnt[i] = cnt;
        }
        s_tick_ready = was_ready;
        return false;
    }

    s_settings = *settings;
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const uint16_t cnt = (uint16_t)HAL_FDCAN_GetTimestampCounter(s_can[i]);
        s_ts_tick_ns[i] = app_ts_tick_ns(s_can[i]);
        s_ts_base_us[i] = 0U;
        s_ts_prev_cnt[i] = cnt;
        s_ts_rem_ns[i] = 0U;
        s_ts_anchor_cnt[i] = cnt;
    }
    s_tick_ready = was_ready;
    return true;
}

/* ------------------------------------------------------------------ */
/* ISR side: drain RX FIFO 0 -> ping-pong (or discard in standby)      */
/* ------------------------------------------------------------------ */

static void app_rx_isr_append(uint32_t bus_idx, const FDCAN_RxHeaderTypeDef *hdr,
                              const uint8_t *data, uint64_t timestamp_us)
{
    uint32_t h;
    uint32_t used;
    uint32_t dlc_code;
    uint32_t payload_len;
    uint32_t record_len;
    uint32_t i;
    bool is_rtr;
    bool is_fd;

    /* Standby / error: dummy consumer. The caller already drained the frame
       out of the HW FIFO; drop it here without touching any ping-pong state,
       so the bus node stays alive and app_loop owns a frozen buffer. */
    if (!s_log_open)
    {
        return;
    }

    is_fd = (hdr->FDFormat == FDCAN_FD_CAN);
    dlc_code = hdr->DataLength;
    if (dlc_code > 15U)
    {
        dlc_code = 15U;
    }
    if (!is_fd && (dlc_code > 8U))
    {
        dlc_code = 8U;
    }
    payload_len = s_dlc_bytes[dlc_code];
    is_rtr = (hdr->RxFrameType == FDCAN_REMOTE_FRAME);
    record_len = LOG_RECORD_HEADER_SIZE + (is_rtr ? 0U : payload_len);

    h = s_pp_half;
    used = s_half_used[h];
    if ((s_half_full[h] != 0U) || ((PP_HALF_BYTES - used) < record_len))
    {
        const uint32_t o = h ^ 1U;

        s_half_full[h] = true;
        if (s_half_full[o] != 0U)
        {
            s_loss_ram++;               /* consumer too slow: drop this frame */
            return;
        }
        s_pp_half = o;
        h = o;
        used = s_half_used[h];
    }

    /* Serialize directly into the active half; only the bytes the frame
       carries are copied. Multibyte fields remain little-endian on disk. */
    for (i = 0U; i < 8U; i++)
    {
        s_half[h][used + i] = (uint8_t)(timestamp_us >> (i * 8U));
    }
    for (i = 0U; i < 4U; i++)
    {
        s_half[h][used + 8U + i] = (uint8_t)(hdr->Identifier >> (i * 8U));
    }
    s_half[h][used + 12U] = (uint8_t)payload_len;
    s_half[h][used + 13U] = (uint8_t)(bus_idx + 1U);
    s_half[h][used + 14U] =
        (is_fd && (hdr->BitRateSwitch == FDCAN_BRS_ON)) ? 1U : 0U;
    s_half[h][used + 15U] =
        (is_rtr ? 1U : 0U) | (is_fd ? 2U : 0U);
    if (!is_rtr)
    {
        for (i = 0U; i < payload_len; i++)
        {
            s_half[h][used + LOG_RECORD_HEADER_SIZE + i] = data[i];
        }
    }

    used += record_len;
    s_half_used[h] = used;
    s_frame_total++;
    s_traffic_at = HAL_GetTick();       /* drives idle <-> running */
}

/* CubeMX-generated FDCANx_IT0_IRQHandler -> HAL_FDCAN_IRQHandler lands here.
   This is the single drain point for all three buses. */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    const uint32_t bus = app_bus_of(hfdcan);

    if (bus >= CAN_BUS_COUNT)
    {
        return;
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        s_loss_fifo++;                  /* HW FIFO overrun: ISR fell behind */
    }

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
        FDCAN_RxHeaderTypeDef hdr;
        uint8_t data[64];
        /* Place each frame's start-of-frame capture on the microsecond
           timeline using the anchor published by app_tick_hook(): frame time
           = base_us + (capture - anchor_cnt) * tick. The base is a
           counter-driven microsecond timebase, so it does not jump backwards
           when SysTick is delayed. The signed 16-bit difference is exact
           while the frame is within 32.7 ms of the anchor (one anchor per ms
           and only microseconds of ISR latency). The result is then made
           relative to the session origin (button press). */
        const uint64_t base_us    = s_ts_base_us[bus];
        const uint16_t anchor_cnt = s_ts_anchor_cnt[bus];
        const uint32_t tick_ns    = s_ts_tick_ns[bus];
        const bool     logging    = s_log_open;

        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK)
            {
                break;
            }
            s_bus_fr[bus]++;            /* frame seen on the wire (any mode) */

            if (logging)                /* standby: dummy consumer, drop it */
            {
                const int32_t dt =
                    (int32_t)(int16_t)((uint16_t)hdr.RxTimestamp - anchor_cnt);
                int64_t ts = (int64_t)base_us +
                             (((int64_t)dt * (int64_t)tick_ns) / 1000);

                ts -= (int64_t)s_ts_epoch_us;
                if (ts < 0)
                {
                    ts = 0;
                }

                app_rx_isr_append(bus, &hdr, data, (uint64_t)ts);
            }
        }
    }
}

/* Button EXTI (PC13, rising): latch a wake hint only. The long-press
   decision is made in app_loop() by polling the pin (app_button_poll);
   never debounce or block here. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BUTTON_Pin)
    {
        s_button_evt = true;
    }
}

/* SysTick hook (called from SysTick_Handler immediately after HAL_IncTick()).
   Advances every FDCAN's free-running microsecond timebase by the number of
   timestamp-counter ticks since the previous call, then publishes the
   (base_us, counter) anchor the RX ISR uses to place a start-of-frame
   capture on that timeline. Advancing from the counter - not from
   HAL_GetTick() - keeps the timebase monotonic even though the
   lower-priority SysTick is delayed by the FDCAN RX ISRs. Runs in an
   exception, so it must stay tiny. */
void app_tick_hook(void)
{
    uint32_t i;
    uint32_t primask;

    if (!s_tick_ready)
    {
        return;
    }

    /* FDCAN IT0 has priority 0 and can preempt this SysTick handler (prio
       15), so publish the (base, counter) pairs with interrupts masked to
       keep each pair consistent. The section is a few register reads/writes
       and one multiply/divide per bus. */
    primask = __get_PRIMASK();
    __disable_irq();
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const uint16_t cnt = (uint16_t)HAL_FDCAN_GetTimestampCounter(s_can[i]);
        const uint16_t dc  = (uint16_t)(cnt - s_ts_prev_cnt[i]);
        const uint32_t ns  = s_ts_rem_ns[i] +
                             ((uint32_t)dc * s_ts_tick_ns[i]);

        s_ts_prev_cnt[i]   = cnt;
        s_ts_base_us[i]   += (uint64_t)(ns / 1000U);
        s_ts_rem_ns[i]     = ns % 1000U;
        s_ts_anchor_cnt[i] = cnt;
    }
    __set_PRIMASK(primask);
}

/* ------------------------------------------------------------------ */
/* SD / log lifecycle (thread mode only)                               */
/* ------------------------------------------------------------------ */

/* Rate-limited one-line SD failure report; counts the error. */
static void app_sd_report(const char *what, FRESULT fr, uint32_t bw, uint32_t bytes)
{
    s_write_errors++;
    if ((HAL_GetTick() - s_last_err_log) >= ERR_LOG_GAP_MS)
    {
        s_last_err_log = HAL_GetTick();
        if (bytes != 0U)
        {
            UART_Printf("[APP] SD %s error %s, %lu/%lu B (sd %s)\r\n",
                        what, app_fr_text(fr), (unsigned long)bw,
                        (unsigned long)bytes, Sd_StatusText(Sd_LastStatus()));
        }
        else
        {
            UART_Printf("[APP] SD %s error %s (sd %s)\r\n",
                        what, app_fr_text(fr), Sd_StatusText(Sd_LastStatus()));
        }
    }
}

/* Close file + unmount (idempotent), park in ERROR, schedule a retry. */
static void app_enter_error(void)
{
    if (s_file_open)
    {
        const FRESULT fr = f_close(&s_fil);
        if (fr != FR_OK)
        {
            app_sd_report("close", fr, 0U, 0U);
        }
        s_file_open = false;
    }
    {
        const FRESULT fr = f_mount(NULL, LOG_DRIVE, 0);
        if (fr != FR_OK)
        {
            app_sd_report("unmount", fr, 0U, 0U);
        }
    }
    s_log_open = false;
    app_set_mode(APP_MODE_ERROR);
    s_reopen_at = HAL_GetTick() + RECONNECT_MS;
}

/* Raw write into the open log; true on success. On failure: rate-limited
   report + error count, no state change (the caller decides). */
static bool app_log_write(const void *buf, uint32_t bytes)
{
    FRESULT fr;
    UINT bw = 0U;

    fr = f_write(&s_fil, buf, (UINT)bytes, &bw);
    if ((fr == FR_OK) && (bw == bytes))
    {
        s_byte_total += bw;
        return true;
    }
    app_sd_report("write", fr, bw, bytes);
    return false;
}

/* Append the unwritten remainder of a completed half ([wm, used)) and recycle
   it. Consumer side; may run while the ISR fills the other half -
   single-writer per half. */
static void app_flush_completed(uint32_t h, uint32_t used, uint32_t wm)
{
    if (s_log_open && (wm < used))
    {
        s_flush_count++;
        if (app_log_write(&s_half[h][wm],
                          used - wm))
        {
            if ((s_flush_count % SD_SYNC_EVERY) == 0U)
            {
                const FRESULT fr = f_sync(&s_fil);
                if (fr != FR_OK)
                {
                    app_sd_report("sync", fr, 0U, 0U);
                    app_enter_error();
                }
            }
        }
        else
        {
            app_enter_error();
        }
    }
    s_half_used[h] = 0U;
    s_pp_written[h] = 0U;
    s_half_full[h]  = false;             /* publish recycled half last */
}

/* Idle flush: append the fresh byte prefix [wm, used) of the active half once the
   bus has been quiet, then sync so a power cut at most loses the last
   <IDLE_FLUSH_MS of records. Runs while the ISR may still be appending;
   bytes below the snapshot count are never touched by the producer again. */
static void app_flush_partial(uint32_t h, uint32_t used, uint32_t wm)
{
    if (!s_log_open)
    {
        return;                         /* a stop raced us; stop drains the rest */
    }
    if (app_log_write(&s_half[h][wm], used - wm))
    {
        s_pp_written[h] = used;
        const FRESULT fr = f_sync(&s_fil);
        if (fr != FR_OK)
        {
            app_sd_report("sync", fr, 0U, 0U);
            app_enter_error();
        }
    }
    else
    {
        app_enter_error();
    }
}

/* One flush step per loop iteration. A short PRIMASK snapshot decides what
   to write and in which order - completed halves first, then (only when the
   bus has been quiet >= IDLE_FLUSH_MS) the active half's fresh prefix - so
   a half rotation can never put a later segment's records into the file out
   of order. The writes themselves run with interrupts enabled, so the ISR
   keeps draining the bus while a multi-block write is in flight. */
static void app_flush_pending(bool do_idle)
{
    uint32_t full[PP_HALVES];
    uint32_t used[PP_HALVES];
    uint32_t wm[PP_HALVES];
    uint32_t active;
    uint32_t primask;
    uint32_t h;

    primask = __get_PRIMASK();
    __disable_irq();
    for (h = 0U; h < PP_HALVES; h++)
    {
        full[h] = s_half_full[h];
        used[h] = s_half_used[h];
        wm[h]   = s_pp_written[h];
    }
    active = s_pp_half;
    __set_PRIMASK(primask);

    for (h = 0U; h < PP_HALVES; h++)
    {
        if (full[h])
        {
            app_flush_completed(h, used[h], wm[h]);
        }
    }

    if (do_idle && (used[active] > wm[active]))
    {
        app_flush_partial(active, used[active], wm[active]);
    }
}

/* "LOGddddd.BIN" (8.3, _USE_LFN == 0) -> number, if it matches exactly. */
static bool app_parse_log_name(const char *name, uint32_t *no)
{
    uint32_t v = 0U;
    uint32_t i;

    if ((name[0] != 'L') || (name[1] != 'O') || (name[2] != 'G'))
    {
        return false;
    }
    for (i = 0U; i < 5U; i++)
    {
        const char c = name[3U + i];
        if ((c < '0') || (c > '9'))
        {
            return false;
        }
        v = (v * 10U) + (uint32_t)(c - '0');
    }
    if ((name[8] != '.') || (name[9] != 'B') ||
        (name[10] != 'I') || (name[11] != 'N') || (name[12] != '\0'))
    {
        return false;
    }
    *no = v;
    return true;
}

/* number -> "0:/LOGddddd.BIN" in `out` (>= LOG_NAME_LEN bytes). */
static void app_format_log_name(char *out, uint32_t no)
{
    out[0]  = '0';
    out[1]  = ':';
    out[2]  = '/';
    out[3]  = 'L';
    out[4]  = 'O';
    out[5]  = 'G';
    out[6]  = (char)('0' + (char)((no / 10000U) % 10U));
    out[7]  = (char)('0' + (char)((no / 1000U) % 10U));
    out[8]  = (char)('0' + (char)((no / 100U) % 10U));
    out[9]  = (char)('0' + (char)((no / 10U) % 10U));
    out[10] = (char)('0' + (char)(no % 10U));
    out[11] = '.';
    out[12] = 'B';
    out[13] = 'I';
    out[14] = 'N';
    out[15] = '\0';
}

/* Highest existing LOGddddd.BIN number + 1 (0 if none). Scans the root
   directory so each button start gets a fresh, never-overwritten file. */
static FRESULT app_next_log_no(uint32_t *next)
{
    DIR dir;
    FILINFO fno;
    FRESULT fr;
    uint32_t max_no = 0U;
    bool any = false;

    fr = f_opendir(&dir, LOG_DIR);
    if (fr != FR_OK)
    {
        return fr;
    }
    for (;;)
    {
        fr = f_readdir(&dir, &fno);
        if ((fr != FR_OK) || (fno.fname[0] == '\0'))
        {
            break;
        }
        if ((fno.fattrib & AM_DIR) == 0U)
        {
            uint32_t no;
            if (app_parse_log_name(fno.fname, &no) && (!any || (no >= max_no)))
            {
                max_no = no;
                any = true;
            }
        }
    }
    (void)f_closedir(&dir);

    if (fr != FR_OK)
    {
        return fr;
    }
    if (any && (max_no >= LOG_MAX_NO))
    {
        return FR_DENIED;               /* number space exhausted */
    }
    *next = any ? (max_no + 1U) : 0U;
    return FR_OK;
}

static bool app_parse_u32(const char *text, uint32_t *value)
{
    uint32_t parsed = 0U;
    const char *p = text;

    if ((*p == '\0') || (value == NULL))
    {
        return false;
    }
    while (*p != '\0')
    {
        uint32_t digit;
        if ((*p < '0') || (*p > '9'))
        {
            return false;
        }
        digit = (uint32_t)(*p - '0');
        if (parsed > ((UINT32_MAX - digit) / 10U))
        {
            return false;
        }
        parsed = (parsed * 10U) + digit;
        p++;
    }
    *value = parsed;
    return true;
}

static bool app_parse_bool(const char *text, bool *value)
{
    uint32_t parsed;
    if (!app_parse_u32(text, &parsed) || (parsed > 1U))
    {
        return false;
    }
    *value = (parsed != 0U);
    return true;
}

static bool app_config_set_value(Can_Settings *settings, const char *key,
                                 const char *value)
{
    uint32_t bus_index;
    char expected[32];
    char field[24];

    if (strcmp(key, "version") == 0)
    {
        uint32_t version;
        return app_parse_u32(value, &version) && (version == 1U);
    }

    for (bus_index = 0U; bus_index < CAN_BUS_COUNT; bus_index++)
    {
        const char *fields[] = {
            "enabled", "mode", "nominal_bitrate", "data_bitrate", "brs",
            "listen_only", "auto_retransmission", "accept_standard",
            "accept_extended", "accept_remote"
        };
        uint32_t field_index;

        for (field_index = 0U;
             field_index < (sizeof(fields) / sizeof(fields[0]));
             field_index++)
        {
            (void)snprintf(expected, sizeof(expected), "can%lu.%s",
                           (unsigned long)(bus_index + 1U), fields[field_index]);
            if (strcmp(key, expected) == 0)
            {
                (void)snprintf(field, sizeof(field), "%s", fields[field_index]);
                break;
            }
        }
        if (field_index < (sizeof(fields) / sizeof(fields[0])))
        {
            Can_BusSettings *bus = &settings->bus[bus_index];
            uint32_t number;
            bool boolean;

            if (strcmp(field, "mode") == 0)
            {
                if (strcmp(value, "classic") == 0)
                {
                    bus->mode = CAN_SETTINGS_CLASSIC;
                    return true;
                }
                if (strcmp(value, "fd") == 0)
                {
                    bus->mode = CAN_SETTINGS_FD;
                    return true;
                }
                return false;
            }
            if (strcmp(field, "nominal_bitrate") == 0 ||
                strcmp(field, "data_bitrate") == 0)
            {
                if (!app_parse_u32(value, &number))
                {
                    return false;
                }
                if (strcmp(field, "nominal_bitrate") == 0)
                {
                    bus->nominal_bitrate = number;
                }
                else
                {
                    bus->data_bitrate = number;
                }
                return true;
            }
            if (!app_parse_bool(value, &boolean))
            {
                return false;
            }
            if (strcmp(field, "enabled") == 0)
            {
                bus->enabled = boolean;
            }
            else if (strcmp(field, "brs") == 0)
            {
                bus->bitrate_switch = boolean;
            }
            else if (strcmp(field, "listen_only") == 0)
            {
                bus->listen_only = boolean;
            }
            else if (strcmp(field, "auto_retransmission") == 0)
            {
                bus->auto_retransmission = boolean;
            }
            else if (strcmp(field, "accept_standard") == 0)
            {
                bus->accept_standard = boolean;
            }
            else if (strcmp(field, "accept_extended") == 0)
            {
                bus->accept_extended = boolean;
            }
            else if (strcmp(field, "accept_remote") == 0)
            {
                bus->accept_remote = boolean;
            }
            else
            {
                return false;
            }
            return true;
        }
    }
    return false;
}

static bool app_config_parse(Can_Settings *settings, char *text)
{
    uint32_t seen = 0U;
    char *line = text;

    while (*line != '\0')
    {
        char *end = strchr(line, '\n');
        char *equal;
        uint32_t bit_index;

        if (end != NULL)
        {
            *end = '\0';
        }
        {
            const size_t line_length = strlen(line);
            if ((line_length > 0U) && (line[line_length - 1U] == '\r'))
            {
                line[line_length - 1U] = '\0';
            }
        }
        if (*line == '\0' || *line == '#')
        {
            line = (end == NULL) ? (line + strlen(line)) : (end + 1);
            if (end == NULL)
            {
                break;
            }
            continue;
        }
        if ((strlen(line) >= 127U) || ((equal = strchr(line, '=')) == NULL))
        {
            return false;
        }
        *equal++ = '\0';

        if (strcmp(line, "version") == 0)
        {
            bit_index = 0U;
        }
        else
        {
            uint32_t bus;
            bool found = false;
            char expected[32];
            static const char *const fields[] = {
                "enabled", "mode", "nominal_bitrate", "data_bitrate", "brs",
                "listen_only", "auto_retransmission", "accept_standard",
                "accept_extended", "accept_remote"
            };
            for (bus = 0U; (bus < CAN_BUS_COUNT) && !found; bus++)
            {
                uint32_t field;
                for (field = 0U; field < 10U; field++)
                {
                    (void)snprintf(expected, sizeof(expected), "can%lu.%s",
                                   (unsigned long)(bus + 1U), fields[field]);
                    if (strcmp(line, expected) == 0)
                    {
                        bit_index = 1U + (bus * 10U) + field;
                        found = true;
                        break;
                    }
                }
            }
            if (!found)
            {
                return false;
            }
        }
        if ((seen & (1UL << bit_index)) != 0U ||
            !app_config_set_value(settings, line, equal))
        {
            return false;
        }
        seen |= (1UL << bit_index);
        if (end == NULL)
        {
            break;
        }
        line = end + 1;
    }
    return (seen == 0x7FFFFFFFUL) && can_settings_validate(settings);
}

static FRESULT app_config_read(Can_Settings *settings)
{
    FIL file;
    FRESULT fr;
    UINT bytes_read = 0U;
    FSIZE_t file_size;

    fr = f_open(&file, CONFIG_PATH, FA_READ);
    if (fr != FR_OK)
    {
        return fr;
    }
    file_size = f_size(&file);
    if (file_size >= sizeof(s_config_text))
    {
        (void)f_close(&file);
        return FR_INVALID_PARAMETER;
    }
    fr = f_read(&file, s_config_text, (UINT)file_size, &bytes_read);
    if ((fr == FR_OK) && (bytes_read == (UINT)file_size))
    {
        s_config_text[bytes_read] = '\0';
        if (!app_config_parse(settings, s_config_text))
        {
            fr = FR_INVALID_PARAMETER;
        }
    }
    else if (fr == FR_OK)
    {
        fr = FR_DISK_ERR;
    }
    {
        const FRESULT close_fr = f_close(&file);
        if ((fr == FR_OK) && (close_fr != FR_OK))
        {
            fr = close_fr;
        }
    }
    return fr;
}

static FRESULT app_config_write(const Can_Settings *settings)
{
    FIL file;
    FRESULT fr;
    UINT bytes_written = 0U;
    int length;
    uint32_t i;

    length = snprintf(s_config_text, sizeof(s_config_text), "version=1\n");
    if ((length < 0) || ((size_t)length >= sizeof(s_config_text)))
    {
        return FR_INVALID_PARAMETER;
    }
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const Can_BusSettings *bus = &settings->bus[i];
        const int remaining = (int)(sizeof(s_config_text) - (size_t)length);
        const int added = snprintf(
            &s_config_text[length], (size_t)remaining,
            "can%lu.enabled=%u\n"
            "can%lu.mode=%s\n"
            "can%lu.nominal_bitrate=%lu\n"
            "can%lu.data_bitrate=%lu\n"
            "can%lu.brs=%u\n"
            "can%lu.listen_only=%u\n"
            "can%lu.auto_retransmission=%u\n"
            "can%lu.accept_standard=%u\n"
            "can%lu.accept_extended=%u\n"
            "can%lu.accept_remote=%u\n",
            (unsigned long)(i + 1U), bus->enabled ? 1U : 0U,
            (unsigned long)(i + 1U),
            (bus->mode == CAN_SETTINGS_CLASSIC) ? "classic" : "fd",
            (unsigned long)(i + 1U), (unsigned long)bus->nominal_bitrate,
            (unsigned long)(i + 1U), (unsigned long)bus->data_bitrate,
            (unsigned long)(i + 1U), bus->bitrate_switch ? 1U : 0U,
            (unsigned long)(i + 1U), bus->listen_only ? 1U : 0U,
            (unsigned long)(i + 1U), bus->auto_retransmission ? 1U : 0U,
            (unsigned long)(i + 1U), bus->accept_standard ? 1U : 0U,
            (unsigned long)(i + 1U), bus->accept_extended ? 1U : 0U,
            (unsigned long)(i + 1U), bus->accept_remote ? 1U : 0U);
        if ((added < 0) || (added >= remaining))
        {
            return FR_INVALID_PARAMETER;
        }
        length += added;
    }

    fr = f_open(&file, CONFIG_PATH, FA_WRITE | FA_CREATE_ALWAYS);
    if (fr != FR_OK)
    {
        return fr;
    }
    fr = f_write(&file, s_config_text, (UINT)length, &bytes_written);
    if ((fr == FR_OK) && (bytes_written != (UINT)length))
    {
        fr = FR_DISK_ERR;
    }
    if (fr == FR_OK)
    {
        fr = f_sync(&file);
    }
    {
        const FRESULT close_fr = f_close(&file);
        if ((fr == FR_OK) && (close_fr != FR_OK))
        {
            fr = close_fr;
        }
    }
    return fr;
}

static FRESULT app_config_mount(void)
{
    FRESULT fr = f_mount(NULL, LOG_DRIVE, 0);
    if (fr != FR_OK)
    {
        return fr;
    }
    disk.is_initialized[LOG_DRV] = 0U;
    return f_mount(&s_fs, LOG_DRIVE, 1);
}

static FRESULT app_config_unmount(void)
{
    return f_mount(NULL, LOG_DRIVE, 0);
}

/* Fresh mount + new numbered file. Every button start opens its own
   LOGnnnnn.BIN (FA_CREATE_NEW): nothing is overwritten and nothing is
   appended, so each logging session is one self-contained file. */
static bool app_sd_start(void)
{
    FRESULT fr;
    uint32_t no;
    Can_Settings loaded_settings;

    if (s_file_open)
    {
        (void)f_close(&s_fil);
        s_file_open = false;
    }
    fr = app_config_mount();
    if (fr != FR_OK)
    {
        app_sd_report("mount", fr, 0U, 0U);
        app_enter_error();
        return false;
    }

    can_settings_defaults(&loaded_settings);
    fr = app_config_read(&loaded_settings);
    if (fr != FR_OK && fr != FR_NO_FILE)
    {
        app_sd_report("config read", fr, 0U, 0U);
        app_enter_error();
        return false;
    }
    if (!app_settings_apply(&loaded_settings))
    {
        UART_Printf("[APP] CAN config apply failed; logging not started\r\n");
        app_enter_error();
        return false;
    }
    if (fr == FR_NO_FILE)
    {
        fr = app_config_write(&loaded_settings);
        if (fr != FR_OK)
        {
            app_sd_report("config create", fr, 0U, 0U);
            app_enter_error();
            return false;
        }
        UART_Printf("[APP] no CANCFG.TXT; saved lowest-rate defaults\r\n");
    }

    fr = app_next_log_no(&no);
    if (fr != FR_OK)
    {
        app_sd_report("scan", fr, 0U, 0U);
        app_enter_error();
        return false;
    }
    app_format_log_name(s_log_name, no);

    fr = f_open(&s_fil, s_log_name, FA_WRITE | FA_CREATE_NEW);
    if (fr != FR_OK)
    {
        app_sd_report("open", fr, 0U, 0U);
        app_enter_error();
        return false;
    }
    s_file_open = true;

    /* Reset per-session state before the ISR is allowed to append. */
    s_pp_half = 0U;
    s_half_full[0] = false;
    s_half_full[1] = false;
    s_half_used[0] = 0U;
    s_half_used[1] = 0U;
    s_pp_written[0] = 0U;
    s_pp_written[1] = 0U;
    s_frame_total  = 0U;
    s_loss_ram     = 0U;
    s_loss_fifo    = 0U;
    s_loss_prev    = 0U;
    s_fifo_prev    = 0U;
    s_byte_total   = 0U;
    s_flush_count  = 0U;
    s_traffic_at   = 0U;
    {
        uint32_t i;
        for (i = 0U; i < CAN_BUS_COUNT; i++)
        {
            s_bus_fr[i]     = 0U;
            s_bus_fr_prev[i] = 0U;
        }
    }

    if (!app_log_write(s_log_header, sizeof(s_log_header)))
    {
        app_enter_error();
        return false;
    }

    /* Session timebase: timestamps start at 0 at the button press. Latch the
       origin before the ISR is allowed to append. */
    s_ts_epoch_us = app_ts_now_us(0U);

    s_log_open = true;                              /* ISR starts recording */
    app_set_mode(APP_MODE_IDLE);
    UART_Printf("[APP] logging to %s\r\n", s_log_name);
    return true;
}

/* Stop: freeze the ISR, drain what is pending, close (final sync), unmount. */
static void app_stop_log(void)
{
    uint32_t h;
    bool ok = true;
    FRESULT fr;

    s_log_open = false;                 /* ISR discards from here; pp frozen */

    for (h = 0U; (h < PP_HALVES) && ok; h++)
    {
        if (s_half_full[h])
        {
            const uint32_t wm = s_pp_written[h];    /* partial flushes already wrote this prefix */
            const uint32_t used = s_half_used[h];
            if (wm < used)
            {
                ok = app_log_write(&s_half[h][wm], used - wm);
            }
            s_half_used[h] = 0U;
            s_half_full[h] = false;
            s_pp_written[h] = 0U;
        }
    }
    if (ok)
    {
        /* Partial tail of the active half: only the records not yet
           written by an idle flush. Both indices are stable here because
           s_log_open is already false. */
        const uint32_t wm   = s_pp_written[s_pp_half];
        const uint32_t used = s_half_used[s_pp_half];
        if (used > wm)
        {
            ok = app_log_write(&s_half[s_pp_half][wm], used - wm);
        }
    }

    if (s_file_open)
    {
        fr = f_close(&s_fil);           /* includes final f_sync */
        if (fr != FR_OK)
        {
            app_sd_report("close", fr, 0U, 0U);
            ok = false;
        }
        s_file_open = false;
    }
    fr = f_mount(NULL, LOG_DRIVE, 0);
    if (fr != FR_OK)
    {
        app_sd_report("unmount", fr, 0U, 0U);
        ok = false;
    }

    s_pp_half = 0U;
    s_half_full[0] = false;
    s_half_full[1] = false;
    s_half_used[0] = 0U;
    s_half_used[1] = 0U;
    s_pp_written[0] = 0U;
    s_pp_written[1] = 0U;

    if (ok)
    {
        UART_Printf("[APP] log stopped: %lu B on %s; SD safe to remove\r\n",
                    (unsigned long)s_byte_total, s_log_name);
        app_set_mode(APP_MODE_STANDBY);
    }
    else
    {
        /* app_log_write already reported and counted. */
        app_set_mode(APP_MODE_ERROR);
        s_reopen_at = HAL_GetTick() + RECONNECT_MS;
    }
}

/* ------------------------------------------------------------------ */
/* Button / LED / report (thread mode)                                 */
/* ------------------------------------------------------------------ */

static void app_on_button(void)
{
    switch (s_mode)
    {
        case APP_MODE_STANDBY:
            UART_Printf("[APP] button: start\r\n");
            (void)app_sd_start();       /* -> IDLE or ERROR */
            break;

        case APP_MODE_IDLE:
        case APP_MODE_RUNNING:
            UART_Printf("[APP] button: stop\r\n");
            app_stop_log();
            break;

        case APP_MODE_ERROR:
            UART_Printf("[APP] button: retry\r\n");
            (void)app_sd_start();
            break;

        default:
            break;
    }
}

static void app_usb_reply(const char *text)
{
    const uint16_t length = (uint16_t)strlen(text);
    if (!usb_cdc_write(text, length))
    {
        UART_Printf("[USB] response queue full\r\n");
    }
}

static void app_usb_start_logging(void)
{
    if (s_mode != APP_MODE_STANDBY)
    {
        app_usb_reply("ERR BUSY\r\n");
        return;
    }
    if (app_sd_start())
    {
        app_usb_reply("OK STARTED\r\n");
    }
    else
    {
        app_usb_reply("ERR START_FAILED\r\n");
    }
}

static void app_usb_stop_logging(void)
{
    if ((s_mode != APP_MODE_IDLE) && (s_mode != APP_MODE_RUNNING))
    {
        app_usb_reply("ERR NOT_LOGGING\r\n");
        return;
    }
    app_stop_log();
    app_usb_reply((s_mode == APP_MODE_STANDBY)
                      ? "OK STOPPED\r\n"
                      : "ERR STOP_FAILED\r\n");
}

static uint32_t app_parse_bus_name(const char *name)
{
    if (strcmp(name, "CAN1") == 0)
    {
        return 0U;
    }
    if (strcmp(name, "CAN2") == 0)
    {
        return 1U;
    }
    if (strcmp(name, "CAN3") == 0)
    {
        return 2U;
    }
    return CAN_BUS_COUNT;
}

static uint32_t app_split_tokens(char *line, char **tokens, uint32_t capacity)
{
    uint32_t count = 0U;
    char *p = line;

    while (*p != '\0')
    {
        while ((*p == ' ') || (*p == '\t'))
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
        if (count >= capacity)
        {
            return capacity + 1U;
        }
        tokens[count++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t'))
        {
            p++;
        }
        if (*p != '\0')
        {
            *p++ = '\0';
        }
    }
    return count;
}

static void app_usb_get_settings(void)
{
    uint32_t i;
    char response[256];

    (void)usb_cdc_write("OK BEGIN\r\n", 10U);
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const Can_BusSettings *bus = &s_settings.bus[i];
        const int length = snprintf(
            response, sizeof(response),
            "CAN%lu enabled=%u mode=%s nominal_bitrate=%lu "
            "data_bitrate=%lu brs=%u listen_only=%u auto_retransmission=%u "
            "accept_standard=%u accept_extended=%u accept_remote=%u\r\n",
            (unsigned long)(i + 1U), bus->enabled ? 1U : 0U,
            (bus->mode == CAN_SETTINGS_CLASSIC) ? "classic" : "fd",
            (unsigned long)bus->nominal_bitrate,
            (unsigned long)bus->data_bitrate,
            bus->bitrate_switch ? 1U : 0U,
            bus->listen_only ? 1U : 0U,
            bus->auto_retransmission ? 1U : 0U,
            bus->accept_standard ? 1U : 0U,
            bus->accept_extended ? 1U : 0U,
            bus->accept_remote ? 1U : 0U);
        if ((length <= 0) || ((size_t)length >= sizeof(response)) ||
            !usb_cdc_write(response, (uint16_t)length))
        {
            UART_Printf("[USB] settings response queue full\r\n");
            return;
        }
    }
    app_usb_reply("OK END\r\n");
}

static bool app_usb_set(const char *bus_name, const char *field,
                        const char *value)
{
    Can_Settings candidate = s_settings;
    char key[40];
    const uint32_t bus = app_parse_bus_name(bus_name);

    if (bus >= CAN_BUS_COUNT)
    {
        app_usb_reply("ERR INVALID_BUS\r\n");
        return false;
    }
    if (s_mode != APP_MODE_STANDBY)
    {
        app_usb_reply("ERR BUSY\r\n");
        return false;
    }
    (void)snprintf(key, sizeof(key), "can%lu.%s",
                   (unsigned long)(bus + 1U), field);
    if (!app_config_set_value(&candidate, key, value))
    {
        app_usb_reply("ERR INVALID_VALUE\r\n");
        return false;
    }
    if ((strcmp(field, "mode") == 0) && (strcmp(value, "classic") == 0))
    {
        candidate.bus[bus].bitrate_switch = false;
    }
    if (!can_settings_validate(&candidate))
    {
        app_usb_reply("ERR INVALID_VALUE\r\n");
        return false;
    }
    if (!app_settings_apply(&candidate))
    {
        app_usb_reply("ERR CAN_APPLY_FAILED\r\n");
        return false;
    }
    app_usb_reply("OK SET\r\n");
    return true;
}

static void app_usb_save_settings(void)
{
    FRESULT fr;
    FRESULT unmount_fr;

    if (s_mode != APP_MODE_STANDBY)
    {
        app_usb_reply("ERR BUSY\r\n");
        return;
    }
    fr = app_config_mount();
    if (fr == FR_OK)
    {
        fr = app_config_write(&s_settings);
        unmount_fr = app_config_unmount();
        if ((fr == FR_OK) && (unmount_fr != FR_OK))
        {
            fr = unmount_fr;
        }
    }
    if (fr == FR_OK)
    {
        app_usb_reply("OK SAVED\r\n");
    }
    else
    {
        UART_Printf("[APP] settings save failed: %s\r\n", app_fr_text(fr));
        app_usb_reply("ERR SD\r\n");
    }
}

static void app_usb_load_settings(void)
{
    Can_Settings loaded;
    FRESULT fr;
    FRESULT unmount_fr;

    if (s_mode != APP_MODE_STANDBY)
    {
        app_usb_reply("ERR BUSY\r\n");
        return;
    }
    fr = app_config_mount();
    if (fr == FR_OK)
    {
        can_settings_defaults(&loaded);
        fr = app_config_read(&loaded);
        unmount_fr = app_config_unmount();
        if ((fr == FR_OK) && (unmount_fr != FR_OK))
        {
            fr = unmount_fr;
        }
    }
    if (fr == FR_OK)
    {
        if (app_settings_apply(&loaded))
        {
            app_usb_reply("OK LOADED\r\n");
        }
        else
        {
            app_usb_reply("ERR CAN_APPLY_FAILED\r\n");
        }
    }
    else
    {
        UART_Printf("[APP] settings load failed: %s\r\n", app_fr_text(fr));
        app_usb_reply((fr == FR_NO_FILE) ? "ERR NO_CONFIG\r\n" : "ERR SD_OR_CONFIG\r\n");
    }
}

static void app_usb_process_line(char *line)
{
    char *tokens[4];
    const uint32_t count = app_split_tokens(line, tokens, 4U);

    if (count == 0U)
    {
        return;
    }
    if (count > 4U)
    {
        app_usb_reply("ERR TOO_MANY_FIELDS\r\n");
        return;
    }
    if ((count == 1U) && (strcmp(tokens[0], "HELP") == 0))
    {
        app_usb_reply(
            "OK COMMANDS: HELP | GET | SET CAN1..CAN3 key value | "
            "SAVE | LOAD | DEFAULTS | START | STOP\r\n");
    }
    else if ((count == 1U) && (strcmp(tokens[0], "GET") == 0))
    {
        app_usb_get_settings();
    }
    else if ((count == 4U) && (strcmp(tokens[0], "SET") == 0))
    {
        (void)app_usb_set(tokens[1], tokens[2], tokens[3]);
    }
    else if ((count == 1U) && (strcmp(tokens[0], "SAVE") == 0))
    {
        app_usb_save_settings();
    }
    else if ((count == 1U) && (strcmp(tokens[0], "LOAD") == 0))
    {
        app_usb_load_settings();
    }
    else if ((count == 1U) && (strcmp(tokens[0], "DEFAULTS") == 0))
    {
        Can_Settings defaults;
        if (s_mode != APP_MODE_STANDBY)
        {
            app_usb_reply("ERR BUSY\r\n");
            return;
        }
        can_settings_defaults(&defaults);
        if (app_settings_apply(&defaults))
        {
            app_usb_reply("OK DEFAULTS (use SAVE to persist)\r\n");
        }
        else
        {
            app_usb_reply("ERR CAN_APPLY_FAILED\r\n");
        }
    }
    else if ((count == 1U) && (strcmp(tokens[0], "START") == 0))
    {
        app_usb_start_logging();
    }
    else if ((count == 1U) && (strcmp(tokens[0], "STOP") == 0))
    {
        app_usb_stop_logging();
    }
    else
    {
        app_usb_reply("ERR UNKNOWN_COMMAND\r\n");
    }
}

static void app_usb_service(void)
{
    int32_t value;

    usb_cdc_task();
    while ((value = usb_cdc_read_char()) >= 0)
    {
        const char ch = (char)value;
        if (ch == '\r')
        {
            continue;
        }
        if (ch == '\n')
        {
            if (s_usb_line_overflow)
            {
                app_usb_reply("ERR LINE_TOO_LONG\r\n");
            }
            else
            {
                s_usb_line[s_usb_line_length] = '\0';
                app_usb_process_line(s_usb_line);
            }
            s_usb_line_length = 0U;
            s_usb_line_overflow = false;
        }
        else if (!s_usb_line_overflow)
        {
            if (s_usb_line_length < (USB_LINE_SIZE - 1U))
            {
                s_usb_line[s_usb_line_length++] = ch;
            }
            else
            {
                s_usb_line_overflow = true;
            }
        }
    }
}

/* Debounced long press: the EXTI ISR only latches s_button_evt as a wake
   hint; the decision is made here by polling the pin, so a press is never
   lost to a bounce dip sampled right after the edge or while the loop is
   briefly busy. The action fires once when the pin stays high continuously
   for BTN_HOLD_MS (1 s). A low persisting >= BTN_DEBOUNCE_MS aborts the
   hold (bounces shorter than that are ignored and the timer keeps running);
   after an accepted press the pin must be released, and BTN_LOCKOUT_MS
   passes, before a new press is counted. The tick is sampled here (not
   passed in) so the windows are measured from when the pin state changed. */
static void app_button_poll(void)
{
    const uint32_t now = HAL_GetTick();
    const bool pressed = (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_SET);

    s_button_evt = false;               /* consume the EXTI hint; pin state decides */

    switch (s_btn_stage)
    {
        case 0:                         /* armed: wait for a press */
            if (pressed && ((int32_t)(now - s_btn_lockout) >= 0))
            {
                s_btn_stage   = 1U;
                s_btn_hold_at = now;
            }
            break;

        case 1:                         /* holding: count toward BTN_HOLD_MS */
            if (!pressed)
            {
                s_btn_stage  = 2U;      /* possible release: debounce it */
                s_btn_low_at = now;
            }
            else if ((uint32_t)(now - s_btn_hold_at) >= BTN_HOLD_MS)
            {
                s_btn_stage  = 3U;      /* accepted: fire once, wait for release */
                s_btn_lockout = now + BTN_LOCKOUT_MS;
                app_on_button();
            }
            break;

        case 2:                         /* low seen while holding: bounce or real release? */
            if (pressed)
            {
                s_btn_stage = 1U;       /* bounce recovered: keep the same press */
            }
            else if ((uint32_t)(now - s_btn_low_at) >= BTN_DEBOUNCE_MS)
            {
                s_btn_stage = 0U;       /* real release: abort the press */
            }
            break;

        default:                        /* 3 = accepted: require a full release */
            if (!pressed)
            {
                s_btn_stage = 0U;
            }
            break;
    }
}

static void app_led_update(uint32_t now)
{
    switch (s_mode)
    {
        case APP_MODE_STANDBY:
            HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);   /* off */
            return;

        case APP_MODE_ERROR:
            HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);     /* solid */
            return;

        case APP_MODE_IDLE:
        case APP_MODE_RUNNING:
        default:
            if ((int32_t)(now - s_led_next) >= 0)
            {
                HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
                s_led_next = now + ((s_mode == APP_MODE_RUNNING)
                                    ? LED_RUNNING_MS : LED_IDLE_MS);
            }
            return;
    }
}

static void app_report(uint32_t now)
{
    Usb_CdcStatus status;
    uint32_t i;
    const uint32_t elapsed_ms = now - s_last_report_at;

    s_next_report = now + REPORT_PERIOD_MS;
    s_last_report_at = now;
    status.mode = (uint8_t)s_mode;
    status.frame_total = s_frame_total;
    status.byte_total = s_byte_total;
    status.loss_ram = (s_loss_ram > UINT16_MAX) ? UINT16_MAX : (uint16_t)s_loss_ram;
    status.loss_fifo = (s_loss_fifo > UINT16_MAX) ? UINT16_MAX : (uint16_t)s_loss_fifo;
    status.write_errors = (s_write_errors > UINT16_MAX)
                              ? UINT16_MAX : (uint16_t)s_write_errors;

    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const uint32_t now_fr = s_bus_fr[i];
        const uint32_t frame_delta = now_fr - s_bus_fr_prev[i];
        const uint64_t rate =
            (elapsed_ms == 0U)
                ? 0U
                : ((uint64_t)frame_delta * 1000U) / elapsed_ms;
        FDCAN_ProtocolStatusTypeDef st;

        s_bus_fr_prev[i] = now_fr;
        status.bus_frames[i] = now_fr;
        status.bus_rate[i] = (rate > UINT16_MAX) ? UINT16_MAX : (uint16_t)rate;

        if (!s_settings.bus[i].enabled)
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_DISABLED;
        }
        else if (HAL_FDCAN_GetProtocolStatus(s_can[i], &st) != HAL_OK)
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_READ_ERROR;
        }
        else if (st.BusOff != 0U)
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_OFF;
        }
        else if (st.ErrorPassive != 0U)
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_ERROR_PASSIVE;
        }
        else if (st.Warning != 0U)
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_WARNING;
        }
        else
        {
            status.bus_state[i] = USB_CDC_STATUS_BUS_ACTIVE;
        }
    }
    /* Status is snapshot telemetry: if USB is disconnected or backlogged,
       skip it instead of accumulating stale samples. */
    (void)usb_cdc_send_status(&status);

}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

void app_init(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t i;

    /* Boot state: standby. No SPI/SD/FatFs bring-up here - the button does
       that. The SD CS line is parked high so the card is deselected. */
    SpiDma_Init();
    if (!usb_cdc_init())
    {
        UART_Printf("[USB] TinyUSB initialization failed\r\n");
        Error_Handler();
    }
    s_mode = APP_MODE_STANDBY;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);           /* LED off */
    s_last_report_at = now;
    s_next_report = now + REPORT_PERIOD_MS;
    s_led_next = 0U;

    can_settings_defaults(&s_settings);
    if (!app_settings_apply(&s_settings))
    {
        UART_Printf("[APP] CAN settings initialization failed\r\n");
        Error_Handler();
    }
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        UART_Printf("[APP] FDCAN%lu %s (%s, %lu bit/s, RX dummy)\r\n",
                    (unsigned long)(i + 1U),
                    s_settings.bus[i].enabled ? "started" : "disabled",
                    s_settings.bus[i].listen_only ? "listen-only" : "normal",
                    (unsigned long)s_settings.bus[i].nominal_bitrate);
    }

    /* Seed every timebase at its current counter value, then let the SysTick
       hook advance it. */
    for (i = 0U; i < CAN_BUS_COUNT; i++)
    {
        const uint16_t cnt = (uint16_t)HAL_FDCAN_GetTimestampCounter(s_can[i]);

        s_ts_base_us[i]    = 0U;
        s_ts_prev_cnt[i]   = cnt;
        s_ts_rem_ns[i]     = 0U;
        s_ts_anchor_cnt[i] = cnt;
    }
    s_tick_ready = true;

    UART_Printf("[APP] standby: default CAN rate 125000 bit/s; SD off - "
                "USB CDC accepts HELP/GET/SET/SAVE/LOAD\r\n");
}

void app_loop(void)
{
    const uint32_t now = HAL_GetTick();

    app_usb_service();

    /* 1. Flush completed halves; also flush the partial remainder still
          buffered in RAM once the bus has been quiet for IDLE_FLUSH_MS, so a
          stop or power cut on a quiet session loses at most the last 2 s. */
    {
        const bool idle_flush =
            ((s_mode == APP_MODE_IDLE) || (s_mode == APP_MODE_RUNNING)) &&
            (s_traffic_at != 0U) &&
            ((int32_t)(now - s_traffic_at) >= (int32_t)IDLE_FLUSH_MS);
        app_flush_pending(idle_flush);
    }

    /* 1b. Report each frame-drop burst as it happens - the CDC snapshot
          only shows cumulative totals, which hide when a drop occurred. */
    {
        const uint32_t loss = s_loss_ram + s_loss_fifo;
        const uint32_t fifo = s_loss_fifo;
        if ((loss != s_loss_prev) || (fifo != s_fifo_prev))
        {
            UART_Printf("[APP] drop +%lu (ram) +%lu (hw-fifo) since last loop"
                        " - SD write behind?\r\n",
                        (unsigned long)(loss - s_loss_prev),
                        (unsigned long)(fifo - s_fifo_prev));
            s_loss_prev = loss;
            s_fifo_prev = fifo;
        }
    }

    /* 2. Button: debounced 1 s long press applies the mode toggle. */
    app_button_poll();

    /* 3. Error mode: retry the SD bring-up on schedule. */
    if ((s_mode == APP_MODE_ERROR) && ((int32_t)(now - s_reopen_at) >= 0))
    {
        (void)app_sd_start();
    }

    /* 4. Running/idle follow the traffic seen in the trailing window. The
          tick is re-sampled here (not the loop-top `now`) and the comparison
          is signed: step 1 may have blocked on an SD flush while frames kept
          arriving, so a frame newer than the sampled tick must count as live
          traffic. With a stale `now` and an unsigned subtraction the delta
          wrapped and the mode flapped idle/running after every flush. */
    if ((s_mode == APP_MODE_IDLE) || (s_mode == APP_MODE_RUNNING))
    {
        const uint32_t tr_now = HAL_GetTick();
        if ((s_traffic_at != 0U) &&
            ((int32_t)(tr_now - s_traffic_at) < (int32_t)TRAFFIC_TIMEOUT_MS))
        {
            app_set_mode(APP_MODE_RUNNING);
        }
        else
        {
            app_set_mode(APP_MODE_IDLE);
        }
    }

    /* 5. Mode-aware LED pattern. */
    app_led_update(now);

    /* 6. Status snapshot (every mode). Re-sample after possible SD I/O. */
    {
        const uint32_t report_now = HAL_GetTick();
        if ((int32_t)(report_now - s_next_report) >= 0)
        {
            app_report(report_now);
        }
    }
}
