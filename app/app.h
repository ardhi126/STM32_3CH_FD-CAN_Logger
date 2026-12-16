#ifndef APP_H
#define APP_H

/**
  * @file    app.h
  * @brief   Button-controlled 3-channel CAN logger with a 4-state LED.
  *
  * Modes (LED on PA5):
  *   standby  configured FDCAN channels have their RX ISR active, but frames
  *            are discarded (dummy consumer); SD is not mounted -> LED off
  *   idle     SD brought up + volume mounted + a fresh numbered LOGnnnnn.BIN
  *            open, ready, no frame seen for 2 s          -> LED blinks 1 Hz
  *   running  same as idle while frames are arriving        -> LED blinks 8 Hz
  *   error    SD bring-up/mount/open/write/sync failed: log closed, volume
  *            unmounted; retried every 2 s and on button    -> LED solid on
  *
  * The app never logs by itself: app_init() only arms the FDCAN receivers
  * (standby = dummy consumer) and the button (PC13, rising edge, EXTI)
  * toggles standby <-> logging; in error it retries immediately. It is a
  * debounced 1 s long press: the EXTI ISR latches a wake hint and app_loop()
  * polls the pin, firing once when the button has been held continuously
  * for 1 s. Early release aborts the press; an accepted press is locked out
  * for 300 ms and must be fully released before it can fire again.
  * CAN configuration is managed over TinyUSB CDC and persisted as plain text
  * in 0:/CANCFG.TXT; the file is re-read when a button press starts logging.
  *
  * Data flow while logging:
  *   FDCAN RX FIFO 0 (3 HW slots) --ISR drain--> software ping-pong buffer
  *   (2 x 51,200-byte halves) --main loop--> multi-block writes (CMD25) to a
  *   fresh 0:/LOGnnnnn.BIN on FAT32, one file per logging session (next
  *   unused number, never overwritten/appended). After
  *   IDLE_FLUSH_MS (2 s) without a frame the partial buffer still in RAM is
  *   flushed and synced, so quiet sessions don't hold data in RAM only.
  *
  * Capture file format v3:
  *   - 16-byte header: "CANLOGV3", version 3, header length 16, reserved 0.
  *   - Each record: timestamp_us (8), id (4), dlc, bus_id, brs, flags,
  *     then exactly `dlc` payload bytes for a data frame (no data bytes for
  *     remote frames). flags bit 0 is RTR; bit 1 is CAN FD. All multibyte
  *     values are little-endian.
  *   - Existing v1 (headerless) and v2 captures remain readable by the
  *     companion converter.
  *
  * Ping-pong contract (producer = ISR, consumer = app_loop):
  *   - Capacity is 2 x 51,200 bytes. Records never cross half boundaries;
  *     a half is handed to the consumer when the next record will not fit.
  *   - A per-half byte watermark tracks prefixes already on the card, so
  *     idle and full flushes never write any bytes twice and file order
  *     remains linear (flush order fixed by a PRIMASK snapshot).
  *   - All three FDCAN IT0 lines run at NVIC priority (0, 0) with BASEPRI
  *     untouched, so the producer can never be preempted by itself:
  *     single-writer state, no critical sections needed.
  *   - Overflow policy: drop-newest + `loss` counter (split into RAM
  *     overflow vs HW-FIFO overrun). Both halves full is impossible while
  *     app_loop keeps up (that is the definition of not keeping up), so
  *     the flag never wraps into double-bookkeeping.
  *   - f_sync() every 4th full flush (SD_SYNC_EVERY) and after every idle
  *     flush: with continuous traffic up to ~200 KiB of compact data may be
  *     unsynced; with a quiet bus at most the last 2 s.
  *
  * Timestamps remain receive time in microseconds from the FDCAN hardware
  * counter, relative to the start of the logging session.
  */

#include <stdint.h>

/**
 * @brief Logger modes; each maps to one LED indication (see file header).
 */
typedef enum
{
    APP_MODE_STANDBY = 0,   /**< FDCAN alive (frames discarded), SD off.   */
    APP_MODE_IDLE,          /**< Log open, ready, no CAN traffic for 2 s.  */
    APP_MODE_RUNNING,       /**< Log open and frames arriving.             */
    APP_MODE_ERROR          /**< SD failure; auto-retry, log closed.       */
} App_Mode;

/**
 * @brief Initialize TinyUSB CDC and arm configured FDCAN receivers in
 *        standby dummy-consumer mode. Does not touch SPI/SD/FatFs.
 *        Safe to call once after CubeMX peripheral init.
 */
void app_init(void);

/**
 * @brief SysTick hook. Must be called from SysTick_Handler immediately after
 *        HAL_IncTick() (see the USER CODE region in stm32g4xx_it.c). Samples
 *        the FDCAN hardware timestamp counters at each millisecond boundary
 *        so the RX ISR can build microsecond timestamps. Cheap, ISR-safe;
 *        returns without touching anything until app_init() has run.
 */
void app_tick_hook(void);

/**
 * @brief Forever loop body (called from main's USER CODE WHILE).
 *        Services the TinyUSB CDC command protocol, button debounce and mode
 *        toggles, flushing full ping-pong halves to SD, error auto-retry,
 *        mode detection (idle vs running),
 *        LED patterns and the 500 ms USB CDC status report. Never blocks except
 *        for the flush itself.
 */
void app_loop(void);

#endif /* APP_H */
