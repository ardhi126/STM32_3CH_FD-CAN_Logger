#ifndef FATFS_LOOP_TEST_H
#define FATFS_LOOP_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/**
  * @file    fatfs_loop_test.h
  * @brief   Main loop endurance test: continuous write / read / delete on the
  *          SD card while a 500 ms LED heartbeat runs from the same loop.
  *
  * Purpose: prove that the FatFs + SPI3 DMA path leaves the foreground
  * responsive. The module never blocks by itself - FatFs_Loop_Poll() does one
  * bounded unit of SD work per call and returns, so the main loop keeps
  * spinning and the LED keeps its 500 ms cadence. To minimize how long each
  * call holds the CPU, the file is written and read in ONE sector-aligned
  * call so FatFs passes multi-sector blocks to the block layer and the SD
  * driver serves them as CMD25 (pre-erased) / CMD18 streams instead of one
  * command + busy wait per 512 B sector.
  *
  * What is measured (one "[LP]" summary line every 5 s on the debug UART):
  *   - stall max:   worst-case time, in microseconds, between two consecutive
  *                  FatFs_Loop_Poll() calls - i.e. how long the longest single
  *                  FatFs call held the foreground, tagged with the step that
  *                  caused it. This grows when transfers stop running in the
  *                  background or the card is busy programming.
  *   - led jitter:  worst-case lateness of a LED toggle against its 500 ms
  *                  schedule, in milliseconds. Anything near zero means the
  *                  loop was never starved for a visible amount of time.
  *   - cyc / err:   completed write+read+delete cycles and error counts
  *                  (window total / cumulative total), plus the average time
  *                  each phase took per cycle.
  *   - mount line:  logs the volume's sectors-per-cluster, because clusters
  *                  smaller than the test file clip the multi-sector write
  *                  path back to single-sector (slow, busy-wait heavy) writes.
  *
  * Context: foreground only, called from the main loop as often as possible,
  * not re-entrant (_FS_REENTRANT == 0). All storage is static; the main stack
  * is 1 KiB and UART_Printf() uses 192 bytes of it per call.
  */

/**
  * @brief  Prepare the test: build the file path, mount the volume, arm the
  *         LED schedule and start the DWT cycle counter.
  * @param  root_path: FatFs volume path (USERPath, e.g. "0:/"). When the
  *         mount fails the file loop stays disabled and is retried from
  *         FatFs_Loop_Poll() every 2 s; the LED heartbeat runs either way.
  */
void FatFs_Loop_Init(const char *root_path);

/**
  * @brief  Service the test; call it from the main loop with no delay around
  *         it. Toggles the LED when its 500 ms deadline is due, then performs
  *         at most one step of the write / read / delete cycle, then returns.
  */
void FatFs_Loop_Poll(void);

/* True while the volume is mounted and the write/read/delete cycle is running. */
bool FatFs_Loop_IsEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* FATFS_LOOP_TEST_H */
