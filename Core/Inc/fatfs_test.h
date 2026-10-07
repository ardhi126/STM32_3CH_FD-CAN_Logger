#ifndef FATFS_TEST_H
#define FATFS_TEST_H

/**
  * @file    fatfs_test.h
  * @brief   Boot time FatFs API test suite, logged over the LPUART1 debug UART.
  *
  * The suite exercises every FatFs function that is enabled by ffconf.h on the
  * SD card volume: mounting (and formatting a raw card when needed), file and
  * directory CRUD, seek/truncate, the string I/O functions and the expected
  * error codes of each of them. Every check emits one "[TEST] PASS" or
  * "[TEST] FAIL" line on the debug UART; the suite ends with a summary line.
  *
  * Context: foreground / thread context only, one shot at boot. The suite
  * owns the FatFs objects it uses and must not be re-entered. All buffers are
  * statically allocated because the main stack is 1 KiB.
  */

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  Run the whole suite once against the volume at root_path.
  * @param  root_path: FatFs path of the volume, e.g. "0:/" (USERPath).
  * @note   Returns early (after a FAIL summary) when the volume cannot be
  *         mounted; the reason is logged with the SD card layer status.
  */
void FatFs_Test_Run(const char *root_path);

/* Number of checks that passed / failed during the last FatFs_Test_Run(). */
unsigned int FatFs_Test_PassCount(void);
unsigned int FatFs_Test_FailCount(void);

/* Short, statically allocated name for a FatFs FRESULT value (for logging). */
const char *FatFs_FrText(int fr);

#ifdef __cplusplus
}
#endif

#endif /* FATFS_TEST_H */
