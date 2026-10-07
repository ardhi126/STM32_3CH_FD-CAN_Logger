#ifndef SD_SPEED_TEST_H
#define SD_SPEED_TEST_H

/**
  * @file    sd_speed_test.h
  * @brief   Boot time SD card throughput test, logged over the LPUART1 debug UART.
  *
  * Measures sustained write and read speed at two levels:
  *   - FatFs file I/O (f_write + f_sync + f_close / f_read): what an
  *     application actually experiences, FAT bookkeeping included.
  *   - Raw block layer (Sd_WriteSectors / Sd_ReadSectors): the SD card,
  *     SPI3 and DMA path with no FatFs overhead.
  *
  * Timing uses the Cortex-M4 DWT cycle counter (160 MHz), so no GPIO
  * probing is required. Every result is one "[SPD]" line on the debug UART:
  *     [SPD] <level>      <bytes> B, <ms> ms, <KiB/s> KiB/s, <pct>% of wire max
  *
  * The raw write phase reads each 4 KiB window's original contents before
  * overwriting it and restores them afterwards (untimed), so the test leaves
  * the card's data unchanged. The FatFs phases create and remove SPEED.BIN.
  *
  * Context: foreground / thread context only, one shot at boot. All buffers
  * are statically allocated because the main stack is 1 KiB. The test has no
  * dependency on fatfs_test.c and mounts the volume on demand when needed.
  */

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  Run the throughput test once against the volume at root_path.
  * @param  root_path: FatFs path of the volume, e.g. "0:/" (USERPath).
  * @note   Logs and returns early when the SD card is not ready or the
  *         volume cannot be mounted. Ends with an error count summary.
  */
void SdSpeed_Test(const char *root_path);

#ifdef __cplusplus
}
#endif

#endif /* SD_SPEED_TEST_H */
