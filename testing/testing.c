/**
  * @file    testing.c
  * @brief   All bench/test code entry points for the logger firmware.
  *
  * This module is the only test surface main.c sees. The boot sequence here:
  *
  *   test_init()
  *     -> Sd_Init()            card bring-up (CMD0/8/41/58/9 over SPI3 DMA)
  *     -> SdSpeed_Test("0:/")  boot-time throughput test ("[SPD]" lines)
  *     -> FatFs_Loop_Init()    endurance test: continuous write/read/delete
  *                             of LOOP.BIN + 500 ms deadline LED heartbeat
  *   test_loop()               called from the main loop, serves the
  *                             endurance test one bounded step at a time.
  *
  * Concurrency: foreground context only, same rules as every module it calls
  * (single caller, no re-entrancy, no allocation on the 1 KiB main stack).
  */

#include "testing.h"

#include "app_fatfs.h"        /* USERPath, "0:/" volume path        */
#include "fatfs_loop_test.h"  /* endurance test: FatFs_Loop_*       */
#include "sd_card.h"          /* card bring-up and block layer      */
#include "sd_speed_test.h"    /* boot-time throughput test          */
#include "uart.h"             /* debug UART logging                 */

void test_init(void)
{
    /* Bring up the SD card: the SPI3 DMA handles are linked inside
       HAL_SPI_MspInit(), so the driver is usable as soon as MX_SPI3_Init()
       has completed in main(). */
    Sd_Init();
    UART_Printf("SD card: %s\r\n", Sd_StatusText(Sd_LastStatus()));

    /* Measure SD card throughput once at boot: FatFs file I/O and the raw
       block layer, timed with the DWT cycle counter. Logs "[SPD]" result
       lines and removes its test file. */
    SdSpeed_Test(USERPath);

    /* Continuous write / read / delete of LOOP.BIN plus a deadline based
       500 ms LED heartbeat, both served from the main loop through
       test_loop(). */
    FatFs_Loop_Init(USERPath);
}

void test_loop(void)
{
    FatFs_Loop_Poll();
}