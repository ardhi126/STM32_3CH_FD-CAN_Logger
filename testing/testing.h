#ifndef TESTING_H
#define TESTING_H

/**
  * @file    testing.h
  * @brief   Single entry points for every bench/test feature compiled into
  *          this build. main.c deliberately knows nothing about the SD card,
  *          FatFs or the individual test modules - it only calls test_init()
  *          once at boot and test_loop() from the main loop.
  *
  * test_init()  runs all boot-time test setup:
  *   - SD card bring-up over the SPI3 DMA driver (Sd_Init),
  *   - the boot-time throughput test (SdSpeed_Test, "[SPD]" lines),
  *   - the main loop endurance test (FatFs_Loop_Init: continuous
  *     write / read / delete of LOOP.BIN plus the 500 ms LED heartbeat).
  *
  * test_loop()  serves the main-loop endurance test; call it as often as
  * possible with no delay around it (the module never blocks by itself and
  * drives the LED by deadline, so a tight call keeps the blink at 500 ms).
  */

void test_init(void);
void test_loop(void);

#endif /* TESTING_H */