/**
  * @file    fatfs_loop_test.c
  * @brief   Main loop endurance test: continuous write / read / delete on the
  *          SD card while the LED keeps a 500 ms heartbeat from the same loop.
  *
  * The point of the test is foreground responsiveness. The SPI3 DMA driver
  * (spi_dma.c) finishes a transfer from the SPI/DMA interrupt and only then
  * raises its ready flag, so a healthy system lets the main loop keep running
  * while bytes move. This module makes that visible:
  *
  *   - FatFs_Loop_Poll() performs at most ONE bounded unit of SD work per
  *     call (one f_open, one f_write, one f_close, one f_read, one f_unlink)
  *     and returns, so the loop is re-entered many times between LED
  *     deadlines. It never calls HAL_Delay().
  *   - The LED is toggled by deadline (HAL_GetTick based), not by delay, so
  *     any starvation of the foreground shows up as toggle lateness.
  *   - The DWT cycle counter measures the gap between two consecutive
  *     FatFs_Loop_Poll() calls: that gap is exactly how long the longest
  *     single FatFs call held the foreground.
  *
  * To keep the CPU stall as small as possible the file is written and read in
  * ONE sector-aligned call per step. FatFs then issues a multi-sector
  * disk_write()/disk_read(), which sd_card.c serves with CMD25 (ACMD23
  * pre-erase) / CMD18 streams. A 512 B-per-call write would instead flush one
  * sector at a time, paying the card's ~multi-ms per-sector programming busy
  * wait once per sector - the difference is visible directly in "avg wr".
  * The per-cycle metadata (create, close, unlink) is single-sector FAT
  * work and still pays its own busy waits; cluster size is logged at mount
  * because clusters smaller than the file disable the multi-sector path.
  *
  * One summary line is emitted every LOOP_LOG_PERIOD_MS:
  *     [LP] cyc <cycles> err <window>/<total> | avg wr/rd/del <us> |
  *          stall max <us> (<step>) | led <n> tog, jitter max <ms>
  *
  * "stall max" in the low hundreds of microseconds and "jitter max" of 0-1 ms
  * mean the foreground was never held; tens of milliseconds mean something in
  * the call chain is busy-waiting (usually the card's erase/program time).
  *
  * Each cycle creates LOOP.BIN, writes LOOP_FILE_BYTES in one call, closes
  * it, reopens it and verifies every byte against a per-cycle pattern, then
  * deletes it - so the FAT, the directory entries and both directions of the
  * data path are exercised over and over.
  *
  * Storage: FATFS, FIL, the path strings and both I/O buffers are static (the
  * main stack is 1 KiB). Concurrency: foreground only, not re-entrant.
  * Logging is a plain copy into the 1024 byte UART ring, which drains by DMA
  * in the background; the window is 5 s long, so the ring never fills.
  */

#include "fatfs_loop_test.h"

#include "ff.h"
#include "fatfs_test.h"   /* FatFs_FrText() */
#include "main.h"
#include "sd_card.h"
#include "uart.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* Configuration                                                             */
/* ------------------------------------------------------------------------- */

#define LOOP_LED_PERIOD_MS    500U     /* LED toggle period                 */
#define LOOP_LOG_PERIOD_MS    5000U    /* summary line interval             */
#define LOOP_ERR_LOG_GAP_MS   1000U    /* rate limit for failure lines      */
#define LOOP_MOUNT_RETRY_MS   2000U    /* remount attempt while unmounted   */
#define LOOP_BACKOFF_MS       1000U    /* pause after a failure             */

#define LOOP_FILE_NAME        "LOOP.BIN"
#define LOOP_ROOT_MAX          8U      /* "0:/" plus NUL                    */
#define LOOP_PATH_MAX         24U
#define LOOP_FILE_BYTES       4096U    /* file size per cycle               */
#define LOOP_PATTERN_TAG      0x4C503147UL /* per-cycle pattern base        */

/* A whole file is written and read in one sector-aligned call so FatFs's
   direct multi-sector path (disk_write/disk_read with count > 1) engages and
   the SD driver can run CMD25/CMD18 streams instead of per-sector commands. */
_Static_assert((LOOP_FILE_BYTES % 512U) == 0U,
               "LOOP_FILE_BYTES must be a multiple of the 512 byte sector");

/* One non-blocking log line: copy into the UART ring and start the DMA if it
   is idle. No HAL_Delay() - the ring drains at ~11.5 byte/ms and a window of
   5 s carries far less than the 1024 byte capacity. */
#define LOOP_LOG(...)             do { UART_Printf(__VA_ARGS__);         \
                                       UART_SendRaw("\r\n", 2U); } while (0)

/* ------------------------------------------------------------------------- */
/* Cycle state                                                               */
/* ------------------------------------------------------------------------- */

typedef enum
{
    STEP_OPEN_W = 0,   /* f_open(create)                         */
    STEP_WRITE,        /* one f_write of the whole LOOP_FILE_BYTES */
    STEP_CLOSE_W,      /* f_close (commits the file)             */
    STEP_OPEN_R,       /* f_open(read)                           */
    STEP_READ,         /* one f_read of the whole file + verify  */
    STEP_CLOSE_R,      /* f_close                                */
    STEP_DELETE,       /* f_unlink, completes the cycle          */
    STEP_BACKOFF       /* waiting out LOOP_BACKOFF_MS            */
} LoopStep;

static FATFS  s_fs;
static FIL    s_fil;
static char   s_root[LOOP_ROOT_MAX];
static char   s_path[LOOP_PATH_MAX];
static char   s_why[48];          /* rate limited failure detail          */

/* s_io carries the pattern out on write and the data in on read; s_expect
   holds the pattern the read must reproduce. */
static union {
    uint32_t w[LOOP_FILE_BYTES / 4U];
    uint8_t  b[LOOP_FILE_BYTES];
} s_io, s_expect;

static bool     s_enabled;
static bool     s_poll_seen;
static LoopStep s_step;
static uint32_t s_seed;           /* pattern base for the current cycle   */
static uint32_t s_cycle_seq;      /* cycles started since boot            */
static uint32_t s_backoff_until;
static uint32_t s_retry_at;

/* Window statistics, reset by every summary line. */
static uint32_t s_cycles;
static uint32_t s_errors;
static uint32_t s_errors_total;
static uint32_t s_wr_us;
static uint32_t s_rd_us;
static uint32_t s_del_us;
static uint32_t s_gap_max_us;     /* longest gap between two Poll() calls  */
static const char *s_max_step_name; /* step behind the longest single wait */
static uint32_t s_max_step_us;    /* longest single FatFs call, per window */
static uint32_t s_led_toggles;
static uint32_t s_led_max_late;   /* ms, worst LED deadline miss           */
static uint32_t s_next_toggle;
static uint32_t s_next_log;
static uint32_t s_last_err_log;
static uint32_t s_last_poll_cyc;  /* DWT timestamp of the previous Poll()  */

/* ------------------------------------------------------------------------- */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------- */

static void loop_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT       = 0U;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t loop_cyc(void)
{
    return DWT->CYCCNT;
}

/* Cycles -> microseconds (SystemCoreClock = 160 MHz -> 160 cycles/us). */
static uint32_t loop_us(uint32_t cycles)
{
    return cycles / (SystemCoreClock / 1000000U);
}

/* Position dependent pattern, distinct per cycle through s_seed. Regenerated
   from the seed on both sides, so no second "expected file" copy is needed. */
static void loop_fill(uint8_t *buf, uint32_t file_off, uint32_t seed,
                      uint32_t len)
{
    uint32_t *w = (uint32_t *)(void *)buf;
    uint32_t base = file_off / 4U;
    uint32_t i;

    for (i = 0U; i < (len / 4U); i++) {
        w[i] = seed + base + i;
    }
}

/* Count a failure, emit at most one line per second and restart the cycle
   behind a backoff: close the handle (best effort - returns FR_INVALID_OBJECT
   when nothing is open) and drop the file so the next cycle starts clean. */
static void loop_fail(const char *what, const char *why)
{
    uint32_t now = HAL_GetTick();

    s_errors++;
    s_errors_total++;

    if ((now - s_last_err_log) >= LOOP_ERR_LOG_GAP_MS) {
        s_last_err_log = now;
        LOOP_LOG("[LP] FAIL %s: %s (sd %s)", what, why,
                 Sd_StatusText(Sd_LastStatus()));
    }

    (void)f_close(&s_fil);
    (void)f_unlink(s_path);

    s_backoff_until = HAL_GetTick() + LOOP_BACKOFF_MS;
    s_step = STEP_BACKOFF;
}

/* Track the longest single FatFs call in this window for the summary line. */
static void loop_track_step(uint32_t us, const char *name)
{
    if (us > s_max_step_us) {
        s_max_step_us     = us;
        s_max_step_name   = name;
    }
}

/* Mount the volume, drop a stale LOOP.BIN and (re)arm the cycle. The cluster
   size decides whether the whole-file write really becomes one multi-sector
   disk_write(): clusters smaller than LOOP_FILE_BYTES clip it back to
   single-sector updates and keep the per-sector busy waits. */
static void loop_try_mount(void)
{
    FRESULT fr = f_mount(&s_fs, s_root, 1);

    if (fr != FR_OK) {
        s_enabled = false;
        s_retry_at = HAL_GetTick() + LOOP_MOUNT_RETRY_MS;
        if ((HAL_GetTick() - s_last_err_log) >= LOOP_ERR_LOG_GAP_MS) {
            s_last_err_log = HAL_GetTick();
            LOOP_LOG("[LP] f_mount failed: %s (sd %s)", FatFs_FrText(fr),
                     Sd_StatusText(Sd_LastStatus()));
        }
        return;
    }

    /* Leftover from an interrupted run; FR_NO_FILE is the expected answer. */
    (void)f_unlink(s_path);

    s_enabled   = true;
    s_step      = STEP_OPEN_W;
    s_cycles    = 0U;
    s_errors    = 0U;
    s_wr_us     = 0U;
    s_rd_us     = 0U;
    s_del_us    = 0U;
    s_gap_max_us = 0U;

    LOOP_LOG("[LP] mounted %s, %s: %u B/cycle, %u sectors/cluster%s",
             s_root, s_path, (unsigned)LOOP_FILE_BYTES,
             (unsigned)s_fs.csize,
             ((uint32_t)s_fs.csize * 512UL < LOOP_FILE_BYTES)
                 ? " (cluster < file: multi-block write capped)"
                 : " (cluster >= file: one multi-block write)");
}

/* ------------------------------------------------------------------------- */
/* LED heartbeat (deadline based, never blocks)                               */
/* ------------------------------------------------------------------------- */

static void loop_led(void)
{
    uint32_t now = HAL_GetTick();

    if ((int32_t)(now - s_next_toggle) < 0) {
        return;
    }

    /* Missed-deadline statistic: how late this toggle is against schedule. */
    if ((now - s_next_toggle) > s_led_max_late) {
        s_led_max_late = now - s_next_toggle;
    }

    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    s_led_toggles++;

    s_next_toggle += LOOP_LED_PERIOD_MS;
    if ((int32_t)(now - s_next_toggle) >= 0) {
        /* Fell behind by a whole period (or the loop was idle before Init):
           reschedule from now instead of bursting catch-up toggles. */
        s_next_toggle = now + LOOP_LED_PERIOD_MS;
    }
}

/* ------------------------------------------------------------------------- */
/* Summary line                                                              */
/* ------------------------------------------------------------------------- */

static void loop_report(void)
{
    uint32_t now   = HAL_GetTick();
    uint32_t cyc_n = (s_cycles > 0U) ? s_cycles : 1U;
    const char *max_step = (s_max_step_name != NULL) ? s_max_step_name : "-";

    LOOP_LOG("[LP] cyc %lu err %lu/%lu | avg wr %lu us, rd %lu us, del %lu us"
             " | stall max %lu us (%s) | led %lu tog, jitter max %lu ms",
             (unsigned long)s_cycles,
             (unsigned long)s_errors, (unsigned long)s_errors_total,
             (unsigned long)(s_wr_us / cyc_n),
             (unsigned long)(s_rd_us / cyc_n),
             (unsigned long)(s_del_us / cyc_n),
             (unsigned long)s_gap_max_us, max_step,
             (unsigned long)s_led_toggles,
             (unsigned long)s_led_max_late);

    /* Window reset. A cycle that spans this point contributes its time to the
       window but is counted as a cycle in the next one; with cycles an order
       of magnitude shorter than the window the average stays representative. */
    s_cycles       = 0U;
    s_errors       = 0U;
    s_wr_us        = 0U;
    s_rd_us        = 0U;
    s_del_us       = 0U;
    s_gap_max_us   = 0U;
    s_max_step_us  = 0U;
    s_max_step_name = NULL;
    s_led_toggles  = 0U;
    s_led_max_late = 0U;
    s_next_log     = now + LOOP_LOG_PERIOD_MS;
}

/* ------------------------------------------------------------------------- */
/* One unit of SD work per call                                               */
/* ------------------------------------------------------------------------- */

static void loop_step(void)
{
    FRESULT  fr;
    UINT     n = 0U;
    uint32_t t0 = loop_cyc();
    uint32_t us;
    uint32_t i;

    switch (s_step)
    {
        case STEP_OPEN_W:
            fr = f_open(&s_fil, s_path, FA_CREATE_ALWAYS | FA_WRITE);
            us = loop_us(loop_cyc() - t0);
            if (fr != FR_OK) {
                loop_fail("f_open(w)", FatFs_FrText(fr));
                return;
            }
            loop_track_step(us, "open(w)");
            s_wr_us   += us;
            s_seed     = LOOP_PATTERN_TAG ^ (s_cycle_seq * 2654435761UL);
            s_step     = STEP_WRITE;
            break;

        case STEP_WRITE:
            /* Whole file in one sector-aligned call: FatFs writes it with a
               single multi-sector disk_write() (if the cluster allows). */
            loop_fill(s_io.b, 0U, s_seed, LOOP_FILE_BYTES);
            fr = f_write(&s_fil, s_io.b, (UINT)LOOP_FILE_BYTES, &n);
            us = loop_us(loop_cyc() - t0);
            if ((fr != FR_OK) || (n != (UINT)LOOP_FILE_BYTES)) {
                loop_fail("f_write", (fr != FR_OK) ? FatFs_FrText(fr)
                                                   : "short write");
                return;
            }
            loop_track_step(us, "f_write");
            s_wr_us += us;
            s_step   = STEP_CLOSE_W;
            break;

        case STEP_CLOSE_W:
            fr = f_close(&s_fil);
            us = loop_us(loop_cyc() - t0);
            if (fr != FR_OK) {
                loop_fail("f_close(w)", FatFs_FrText(fr));
                return;
            }
            loop_track_step(us, "close(w)");
            s_wr_us += us;
            s_step   = STEP_OPEN_R;
            break;

        case STEP_OPEN_R:
            fr = f_open(&s_fil, s_path, FA_READ);
            us = loop_us(loop_cyc() - t0);
            if (fr != FR_OK) {
                loop_fail("f_open(r)", FatFs_FrText(fr));
                return;
            }
            loop_track_step(us, "open(r)");
            s_rd_us += us;
            s_step   = STEP_READ;
            break;

        case STEP_READ:
            loop_fill(s_expect.b, 0U, s_seed, LOOP_FILE_BYTES);
            fr = f_read(&s_fil, s_io.b, (UINT)LOOP_FILE_BYTES, &n);
            us = loop_us(loop_cyc() - t0);
            if ((fr != FR_OK) || (n != (UINT)LOOP_FILE_BYTES)) {
                loop_fail("f_read", (fr != FR_OK) ? FatFs_FrText(fr)
                                                  : "short read");
                return;
            }
            loop_track_step(us, "f_read");
            s_rd_us += us;

            for (i = 0U; i < LOOP_FILE_BYTES; i++) {
                if (s_io.b[i] != s_expect.b[i]) {
                    snprintf(s_why, sizeof s_why, "data mismatch @%lu",
                             (unsigned long)i);
                    loop_fail("f_read", s_why);
                    return;
                }
            }
            s_step = STEP_CLOSE_R;
            break;

        case STEP_CLOSE_R:
            fr = f_close(&s_fil);
            us = loop_us(loop_cyc() - t0);
            if (fr != FR_OK) {
                loop_fail("f_close(r)", FatFs_FrText(fr));
                return;
            }
            loop_track_step(us, "close(r)");
            s_rd_us += us;
            s_step   = STEP_DELETE;
            break;

        case STEP_DELETE:
            fr = f_unlink(s_path);
            us = loop_us(loop_cyc() - t0);
            if (fr != FR_OK) {
                loop_fail("f_unlink", FatFs_FrText(fr));
                return;
            }
            loop_track_step(us, "f_unlink");
            s_del_us   += us;
            s_cycles   += 1U;
            s_cycle_seq += 1U;
            s_step      = STEP_OPEN_W;
            break;

        case STEP_BACKOFF:
        default:
            if ((int32_t)(HAL_GetTick() - s_backoff_until) >= 0) {
                s_step = STEP_OPEN_W;
            }
            break;
    }
}

/* ------------------------------------------------------------------------- */
/* Public interface                                                          */
/* ------------------------------------------------------------------------- */

void FatFs_Loop_Init(const char *root_path)
{
    size_t len;

    s_enabled    = false;
    s_step       = STEP_BACKOFF;
    s_cycle_seq  = 0U;
    s_errors     = 0U;
    s_errors_total = 0U;
    s_led_toggles  = 0U;
    s_led_max_late = 0U;
    s_last_poll_cyc = loop_cyc();
    s_poll_seen   = false;

    loop_dwt_init();

    /* Arm the LED schedule before any SD work so the heartbeat starts on
       time even when the mount below takes a while or fails. */
    s_next_toggle = HAL_GetTick() + LOOP_LED_PERIOD_MS;
    s_next_log    = HAL_GetTick() + LOOP_LOG_PERIOD_MS;

    if (root_path == NULL) {
        LOOP_LOG("[LP] abort: root path is NULL");
        return;
    }

    s_root[0] = '\0';   /* stays empty when the path is rejected below */
    len = strlen(root_path);
    if ((len == 0U) || (len >= LOOP_ROOT_MAX) ||
        ((len + sizeof LOOP_FILE_NAME) > LOOP_PATH_MAX)) {
        LOOP_LOG("[LP] abort: bad root path");
        return;
    }
    memcpy(s_root, root_path, len);
    s_root[len] = '\0';
    memcpy(s_path, root_path, len);
    memcpy(&s_path[len], LOOP_FILE_NAME, sizeof LOOP_FILE_NAME); /* + NUL */

    loop_try_mount();
}

void FatFs_Loop_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t cyc = loop_cyc();

    /* How long the foreground was away from here: the previous step plus
       everything else the main loop did. This is the "was I held?" metric. */
    if (s_poll_seen) {
        uint32_t gap = loop_us(cyc - s_last_poll_cyc);
        if (gap > s_gap_max_us) {
            s_gap_max_us = gap;
        }
    }
    s_last_poll_cyc = cyc;
    s_poll_seen     = true;

    loop_led();

    if (!s_enabled) {
        /* Volume unusable (no card, mount failed): retry now and then, but
           keep the heartbeat running regardless. */
        if ((s_root[0] != '\0') && ((int32_t)(now - s_retry_at) >= 0)) {
            loop_try_mount();
        }
        return;
    }

    loop_step();

    if ((int32_t)(now - s_next_log) >= 0) {
        loop_report();
    }
}

bool FatFs_Loop_IsEnabled(void)
{
    return s_enabled;
}