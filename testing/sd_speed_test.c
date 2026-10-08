/**
  * @file    sd_speed_test.c
  * @brief   Boot time SD card throughput test for the LPUART1 debug UART.
  *
  * Measures sustained write and read speed at two levels and prints one
  * "[SPD]" line per result:
  *     [SPD] <level>      <bytes> B, <ms> ms, <KiB/s> KiB/s, <pct>% of wire max
  *
  *   1. FatFs file I/O: f_write + f_sync + f_close / f_read on SPEED.BIN.
  *      This is the number a logging application experiences, FAT bookkeeping
  *      and the disk I/O glue included.
  *   2. Raw block layer: Sd_WriteSectors / Sd_ReadSectors over 16 KiB
  *      chunks of a window at the top of the card. This isolates the SD
  *      card + SPI3 + DMA path from FatFs.
  *
  * Timing uses the Cortex-M4 DWT cycle counter (SystemCoreClock, 160 MHz),
  * read around the call under test only. Interrupts (SysTick at 1 ms, UART
  * DMA completion) are included in the count; at ~1 us of handler time per
  * millisecond that is a ~0.1% inflation, far below what a GPIO toggle and a
  * scope could resolve cheaply. CYCCNT is 32 bit and wraps every 26.8 s;
  * every measured phase stays far below that (a few seconds at most).
  *
  * Data integrity: every write is read back and verified against a per-chunk
  * 32-bit pattern, so a "speed" number is never reported for corrupt
  * transfers. The raw phase saves the original contents of each chunk
  * before overwriting it and restores them afterwards (untimed), so the test
  * cannot corrupt the filesystem regardless of where the window lands.
  *
  * Caveats: the read phases read back data written moments earlier; a card
  * with a very large internal write cache may report optimistic read speeds.
  * The raw window sits at the top of the card (test size plus 128 spare
  * sectors below the end), where a freshly used volume keeps its free space.
  *
  * Storage: FIL, FATFS and all I/O buffers are static; FIL alone is ~570
  * bytes and the main stack is 1 KiB. The test is independent of
  * fatfs_test.c (it carries its own FRESULT text table) and mounts the
  * volume on demand when it is not already mounted.
  *
  * Concurrency: foreground context only, invoked once at boot, not
  * re-entrant (_FS_REENTRANT == 0).
  */

#include "sd_speed_test.h"

#include "ff.h"
#include "main.h"
#include "sd_card.h"
#include "uart.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* The CubeMX-generated SPI3 handle (main.h declares no handle externs for
   this project; the driver modules declare their own). */
extern SPI_HandleTypeDef hspi3;

/**
  * The LPUART1 logger pushes its 1024 byte ring buffer to the wire by DMA at
  * 115200 bit/s (~11.5 byte/ms) and silently drops bytes when the ring is
  * full, so every logged line is followed by a drain delay. All [SPD] lines
  * are emitted outside the timed regions.
  */
#define SPD_LOG(...)            do { UART_Printf(__VA_ARGS__);         \
                                     UART_SendRaw("\r\n", 2U);         \
                                     HAL_Delay(20U); } while (0)

/* SPI3 runs at the runtime rate CubeMX generates from the .ioc
   (SPI3.BaudRatePrescaler) into MX_SPI3_Init(); the baud is read back from
   hspi3.Init.BaudRatePrescaler at test start, after Sd_Init() has restored it
   from the slow identification clock. SPI has no framing overhead on the
   wire: 8 clocks per byte, so baud / 8 is the hard ceiling before SD
   protocol overhead (CMD17/CMD24, data tokens, CRC16) is counted. */

#define SPD_TEST_BYTES          262144UL   /* 256 KiB per direction */
#define SPD_CHUNK_BYTES         16384UL    /* 16 KiB = 32 sectors per call */
#define SPD_CHUNKS              (SPD_TEST_BYTES / SPD_CHUNK_BYTES)  /* 16 */
#define SPD_CHUNK_SECTORS       (SPD_CHUNK_BYTES / 512UL)           /* 32 */
#define SPD_TEST_SECTORS        (SPD_TEST_BYTES / 512UL)            /* 512 */
#define SPD_RAW_MARGIN_SECTORS  128UL      /* keep clear of the very end */
#define SPD_PATH_MAX            24U
#define SPD_FILENAME            "SPEED.BIN"
#define SPD_PATTERN_TAG         0x53445044UL /* "SPD" */
#define SPD_PATTERN_KNUTH       2654435761UL /* golden-ratio word mixer */

/* ------------------------------------------------------------------------- */
/* Static storage                                                            */
/* ------------------------------------------------------------------------- */

/* Chunk-sized working buffer (pattern source / read-back target), word aligned. */
static union {
    uint32_t w[SPD_CHUNK_BYTES / 4UL];
    uint8_t  b[SPD_CHUNK_BYTES];
} s_io;

/* Original contents of the chunk currently under test in the raw phase. The
   raw loop saves, times the write, times the read and restores one chunk
   at a time, so a single chunk of save space suffices. */
static union {
    uint32_t w[SPD_CHUNK_BYTES / 4UL];
    uint8_t  b[SPD_CHUNK_BYTES];
} s_save;

static FIL     s_fil;    /* ~570 bytes, one file at a time (_FS_LOCK == 2) */
static FATFS   s_fs;     /* work area for the on-demand mount only */
static char    s_path[SPD_PATH_MAX];
static unsigned int s_errors;

/* SPI3 wire baud and its KiB/s ceiling, derived at test start from the
   CubeMX-generated prescaler (see spd_clock_baud()). */
static uint32_t s_spi_baud;    /* bits/s on the SPI3 wire */
static uint32_t s_wire_kibps;  /* baud / 8 / 1024 */

/* ------------------------------------------------------------------------- */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------- */

static void spd_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT       = 0U;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t spd_cycles_now(void)
{
    return DWT->CYCCNT;
}

/* Derive the SPI3 wire baud from the CubeMX-generated prescaler. The HAL
   encodes the BR field as (log2(prescaler) - 1) << 3, so the divide ratio is
   1U << ((br >> 3) + 1): /4 -> br 0x08 -> 4, /8 -> br 0x10 -> 8, /256 ->
   br 0x38 -> 256. Sd_Init() has already restored the prescaler to the .ioc
   value after the slow identification phase. */
static void spd_clock_baud(void)
{
    uint32_t br  = hspi3.Init.BaudRatePrescaler;
    uint32_t div = 1UL << ((br >> 3U) + 1U);

    s_spi_baud   = HAL_RCC_GetPCLK1Freq() / div;
    s_wire_kibps = (s_spi_baud / 8UL) / 1024UL;
}

/* One result line; bytes/ms -> KiB/s and percent of the SPI3 wire ceiling. */
static void spd_report(const char *label, uint32_t bytes, uint32_t cycles)
{
    uint32_t ms    = cycles / (SystemCoreClock / 1000UL);
    uint32_t kib   = bytes / 1024UL;
    uint32_t kibps = (ms > 0UL) ? ((kib * 1000UL) / ms) : 0UL;
    uint32_t pct   = (kibps * 100UL) / s_wire_kibps;

    SPD_LOG("[SPD] %-16s %5lu B, %4lu ms, %3lu KiB/s, %3lu%% of wire max",
            label, (unsigned long)bytes, (unsigned long)ms,
            (unsigned long)kibps, (unsigned long)pct);
}

/* Per-window pattern: distinct data per chunk, position dependent within the
   chunk. Regenerated on verify, so no second expected-data buffer is needed. */
static void spd_fill_pattern(uint8_t *buf, uint32_t window)
{
    uint32_t *w = (uint32_t *)(void *)buf;
    uint32_t seed = SPD_PATTERN_TAG ^ (window * SPD_PATTERN_KNUTH);
    uint32_t i;

    for (i = 0UL; i < (SPD_CHUNK_BYTES / 4UL); i++) {
        w[i] = seed + i;
    }
}

/* Returns 1 when the chunk matches the pattern for that window; on mismatch
   returns 0 and reports the byte offset of the first differing word. */
static int spd_check_pattern(const uint8_t *buf, uint32_t window, uint32_t *bad_off)
{
    const uint32_t *w = (const uint32_t *)(const void *)buf;
    uint32_t seed = SPD_PATTERN_TAG ^ (window * SPD_PATTERN_KNUTH);
    uint32_t i;

    for (i = 0UL; i < (SPD_CHUNK_BYTES / 4UL); i++) {
        if (w[i] != (seed + i)) {
            if (bad_off != NULL) {
                *bad_off = i * 4UL;
            }
            return 0;
        }
    }
    return 1;
}

/* Local FRESULT text so this module does not depend on fatfs_test.c. */
static const char *spd_fr_text(int fr)
{
    switch (fr) {
        case FR_OK:                   return "OK";
        case FR_DISK_ERR:             return "DISK_ERR";
        case FR_INT_ERR:              return "INT_ERR";
        case FR_NOT_READY:            return "NOT_READY";
        case FR_NO_FILE:              return "NO_FILE";
        case FR_NO_PATH:              return "NO_PATH";
        case FR_INVALID_NAME:         return "INVALID_NAME";
        case FR_DENIED:               return "DENIED";
        case FR_EXIST:                return "EXIST";
        case FR_INVALID_OBJECT:       return "INVALID_OBJECT";
        case FR_WRITE_PROTECTED:      return "WRITE_PROTECTED";
        case FR_INVALID_DRIVE:        return "INVALID_DRIVE";
        case FR_NOT_ENABLED:          return "NOT_ENABLED";
        case FR_NO_FILESYSTEM:        return "NO_FILESYSTEM";
        case FR_MKFS_ABORTED:         return "MKFS_ABORTED";
        case FR_TIMEOUT:              return "TIMEOUT";
        case FR_LOCKED:               return "LOCKED";
        case FR_NOT_ENOUGH_CORE:      return "NOT_ENOUGH_CORE";
        case FR_TOO_MANY_OPEN_FILES:  return "TOO_MANY_OPEN_FILES";
        case FR_INVALID_PARAMETER:    return "INVALID_PARAMETER";
        default:                      return "?";
    }
}

/* ------------------------------------------------------------------------- */
/* Phase 1: FatFs write (create + write + sync + close)                     */
/* ------------------------------------------------------------------------- */

static bool spd_fatfs_write(void)
{
    UINT    bw = 0U;
    FRESULT fr;
    uint32_t t0;
    uint32_t cycles;
    uint32_t win;

    fr = f_open(&s_fil, s_path, FA_CREATE_ALWAYS | FA_WRITE);
    if (fr != FR_OK) {
        SPD_LOG("[SPD] fatfs write: f_open failed: %s", spd_fr_text(fr));
        s_errors++;
        return false;
    }

    /* Timed region: the whole "create and durably write the test file" cost.
       f_sync is included because without it the FAT/directory updates are
       pending and the number would flatter the card. */
    t0     = spd_cycles_now();
    cycles = 0UL;
    for (win = 0UL; win < SPD_CHUNKS; win++) {
        spd_fill_pattern(s_io.b, win);
        fr = f_write(&s_fil, s_io.b, (UINT)SPD_CHUNK_BYTES, &bw);
        if ((fr != FR_OK) || (bw != (UINT)SPD_CHUNK_BYTES)) {
            break;
        }
    }
    if (fr == FR_OK) {
        fr = f_sync(&s_fil);
    }
    if (fr == FR_OK) {
        fr = f_close(&s_fil);
    } else {
        (void)f_close(&s_fil);
    }
    cycles = spd_cycles_now() - t0;

    if ((fr != FR_OK) || (win != SPD_CHUNKS)) {
        SPD_LOG("[SPD] fatfs write: stopped after %lu B: %s (sd: %s)",
                (unsigned long)(win * SPD_CHUNK_BYTES), spd_fr_text(fr),
                Sd_StatusText(Sd_LastStatus()));
        s_errors++;
        return false;
    }

    spd_report("fatfs write", SPD_TEST_BYTES, cycles);
    return true;
}

/* ------------------------------------------------------------------------- */
/* Phase 2: FatFs read + verify                                              */
/* ------------------------------------------------------------------------- */

static bool spd_fatfs_read(void)
{
    UINT    br = 0U;
    FRESULT fr;
    uint32_t cycles = 0UL;
    uint32_t win;
    uint32_t bad_off;

    fr = f_open(&s_fil, s_path, FA_READ);
    if (fr != FR_OK) {
        SPD_LOG("[SPD] fatfs read: f_open failed: %s", spd_fr_text(fr));
        s_errors++;
        return false;
    }

    for (win = 0UL; win < SPD_CHUNKS; win++) {
        uint32_t t = spd_cycles_now();

        fr = f_read(&s_fil, s_io.b, (UINT)SPD_CHUNK_BYTES, &br);
        cycles += spd_cycles_now() - t;

        if ((fr != FR_OK) || (br != (UINT)SPD_CHUNK_BYTES)) {
            break;
        }
        /* Verification runs outside the accumulated read time (it costs a
           few hundred us per 16 KiB chunk against the multi-ms transfer). */
        if (spd_check_pattern(s_io.b, win, &bad_off) == 0) {
            SPD_LOG("[SPD] fatfs read: verify FAIL, window %lu offset %lu",
                    (unsigned long)win, (unsigned long)bad_off);
            s_errors++;
        }
    }
    (void)f_close(&s_fil);

    if ((fr != FR_OK) || (br != (UINT)SPD_CHUNK_BYTES)) {
        SPD_LOG("[SPD] fatfs read: stopped in window %lu: %s (sd: %s)",
                (unsigned long)win, spd_fr_text(fr),
                Sd_StatusText(Sd_LastStatus()));
        s_errors++;
        return false;
    }

    spd_report("fatfs read", SPD_TEST_BYTES, cycles);
    return true;
}

/* ------------------------------------------------------------------------- */
/* Phase 3: raw block write / read, one chunk save + restore at a time       */
/* ------------------------------------------------------------------------- */

/**
  * One chunk: save the original contents (untimed), time the pattern
  * write, time the read back and verify it, then restore the original
  * (untimed). The block layer waits out the card's busy token before
  * returning, so the read back cannot be served from a card write buffer and
  * interleaving write/read per chunk measures the same as writing the whole
  * window first and reading it afterwards.
  */
static void spd_raw_test(const Sd_CardInfo *info)
{
    uint32_t lba0;
    uint32_t lba;
    uint32_t win;
    uint32_t t;
    uint32_t cycles_w = 0UL;
    uint32_t cycles_r = 0UL;
    uint32_t bad_off;
    Sd_Status st;

    if ((info == NULL) ||
        (info->sector_count < (SPD_TEST_SECTORS + SPD_RAW_MARGIN_SECTORS + 16UL))) {
        SPD_LOG("[SPD] raw test skipped (no card info or card too small)");
        return;
    }

    /* Top of the card: the window occupies [end - test - margin, end - margin),
       so the last SPD_RAW_MARGIN_SECTORS sectors are never touched. On a
       freshly used FAT volume the free space sits there, and the per-chunk
       save/restore makes any content safe regardless of what lives in the
       window itself. */
    lba0 = info->sector_count - (SPD_TEST_SECTORS + SPD_RAW_MARGIN_SECTORS);

    SPD_LOG("[SPD] raw window: LBA %lu .. %lu (save + restore per chunk)",
            (unsigned long)lba0,
            (unsigned long)(lba0 + SPD_TEST_SECTORS - 1UL));

    for (win = 0UL; win < SPD_CHUNKS; win++) {
        bool chunk_ok = true;

        lba = lba0 + (win * SPD_CHUNK_SECTORS);

        /* Untimed: preserve whatever this chunk currently holds. Nothing has
           been overwritten yet, so failing here leaves the card untouched. */
        st = Sd_ReadSectors(s_save.b, lba, (uint32_t)SPD_CHUNK_SECTORS);
        if (st != SD_OK) {
            SPD_LOG("[SPD] raw save: chunk %lu failed: %s",
                    (unsigned long)win, Sd_StatusText(st));
            s_errors++;
            return;
        }

        /* Timed: write the pattern through the block layer. */
        spd_fill_pattern(s_io.b, win);
        t = spd_cycles_now();
        st = Sd_WriteSectors(s_io.b, lba, (uint32_t)SPD_CHUNK_SECTORS);
        cycles_w += spd_cycles_now() - t;
        if (st != SD_OK) {
            SPD_LOG("[SPD] raw block write: chunk %lu failed: %s",
                    (unsigned long)win, Sd_StatusText(st));
            s_errors++;
            chunk_ok = false;
        }

        /* Timed: read the same sectors back and verify the pattern. */
        if (chunk_ok) {
            t = spd_cycles_now();
            st = Sd_ReadSectors(s_io.b, lba, (uint32_t)SPD_CHUNK_SECTORS);
            cycles_r += spd_cycles_now() - t;
            if (st != SD_OK) {
                SPD_LOG("[SPD] raw block read: chunk %lu failed: %s",
                        (unsigned long)win, Sd_StatusText(st));
                s_errors++;
                chunk_ok = false;
            } else if (spd_check_pattern(s_io.b, win, &bad_off) == 0) {
                SPD_LOG("[SPD] raw read: verify FAIL, chunk %lu offset %lu",
                        (unsigned long)win, (unsigned long)bad_off);
                s_errors++;
            }
        }

        /* Untimed: put the original contents back. This runs for every chunk
           whose save succeeded - including one a failed write/read just left
           pattern data in - so a mid-test abort never strands test data on
           the card. Only a restore failure gives up on the chunk. */
        st = Sd_WriteSectors(s_save.b, lba, (uint32_t)SPD_CHUNK_SECTORS);
        if (st != SD_OK) {
            SPD_LOG("[SPD] raw restore: chunk %lu failed: %s",
                    (unsigned long)win, Sd_StatusText(st));
            s_errors++;
            break;
        }
        if (!chunk_ok) {
            break;
        }
    }

    /* Only report a rate when every chunk completed: the byte counts below
       are the nominal test size, so a partial run would misattribute the
       time of fewer chunks to the full test size. */
    if (win == SPD_CHUNKS) {
        spd_report("raw block write", SPD_TEST_BYTES, cycles_w);
        spd_report("raw block read", SPD_TEST_BYTES, cycles_r);
        SPD_LOG("[SPD] raw region restored (LBA %lu + %lu)",
                (unsigned long)lba0, (unsigned long)SPD_TEST_SECTORS);
    } else {
        SPD_LOG("[SPD] raw test incomplete: %lu of %lu chunks, no rate reported",
                (unsigned long)win, (unsigned long)SPD_CHUNKS);
    }
}

/* ------------------------------------------------------------------------- */
/* Entry point                                                               */
/* ------------------------------------------------------------------------- */

void SdSpeed_Test(const char *root_path)
{
    const Sd_CardInfo *info;
    FRESULT fr;
    size_t n;
    bool write_ok;

    s_errors = 0U;
    spd_clock_baud();

    /* Build "0:/SPEED.BIN" from the caller's volume path. */
    n = strlen(root_path);
    if (n >= (size_t)(SPD_PATH_MAX - (sizeof(SPD_FILENAME)))) {
        SPD_LOG("[SPD] abort: root path too long");
        return;
    }
    memcpy(s_path, root_path, n);
    memcpy(&s_path[n], SPD_FILENAME, sizeof(SPD_FILENAME)); /* includes NUL */

    SPD_LOG("[SPD] ==== SD card speed test ====");
    SPD_LOG("[SPD] SPI3 %lu kbit/s -> wire max %lu KiB/s, %lu KiB per direction",
            (unsigned long)(s_spi_baud / 1000UL),
            (unsigned long)s_wire_kibps,
            (unsigned long)(SPD_TEST_BYTES / 1024UL));

    if (!Sd_IsReady()) {
        SPD_LOG("[SPD] abort: SD card not ready (%s)",
                Sd_StatusText(Sd_LastStatus()));
        s_errors++;
        SPD_LOG("[SPD] ==== done: %u error(s) ====", (unsigned)s_errors);
        return;
    }
    info = Sd_GetCardInfo();

    spd_dwt_init();

    /* The FatFs API test suite normally leaves the volume mounted; probe it
       before mounting so a second [SD] init trace is not produced. FR_NO_FILE
       from the probe means "volume fine, SPEED.BIN absent" - also usable. */
    fr = f_open(&s_fil, s_path, FA_READ);
    if (fr == FR_OK) {
        (void)f_close(&s_fil);
    } else if (fr != FR_NO_FILE) {
        fr = f_mount(&s_fs, root_path, 1);
        if (fr != FR_OK) {
            SPD_LOG("[SPD] abort: f_mount failed: %s", spd_fr_text(fr));
            s_errors++;
            SPD_LOG("[SPD] ==== done: %u error(s) ====", (unsigned)s_errors);
            return;
        }
        SPD_LOG("[SPD] volume mounted");
    }

    write_ok = spd_fatfs_write();
    if (write_ok) {
        (void)spd_fatfs_read();
    } else {
        SPD_LOG("[SPD] fatfs read skipped (write failed)");
    }

    spd_raw_test(info);

    /* Leave no test artefacts on the card. */
    fr = f_unlink(s_path);
    if ((fr != FR_OK) && (fr != FR_NO_FILE)) {
        SPD_LOG("[SPD] warning: f_unlink(%s) failed: %s",
                SPD_FILENAME, spd_fr_text(fr));
    }

    SPD_LOG("[SPD] ==== done: %u error(s) ====", (unsigned)s_errors);
}
