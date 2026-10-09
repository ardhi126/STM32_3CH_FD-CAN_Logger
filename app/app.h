#ifndef APP_H
#define APP_H

/**
  * @file    app.h
  * @brief   Button-controlled 3-channel CAN logger with a 4-state LED.
  *
  * Modes (LED on PA5):
  *   standby  FDCAN1..3 running (bus monitoring / listen-only) with the RX
  *            ISR active, but frames are discarded (dummy consumer, the
  *            node keeps receiving without acknowledging); SD not
  *            initialized, volume not mounted                 -> LED off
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
  *
  * Data flow while logging:
  *   FDCAN RX FIFO 0 (3 HW slots) --ISR drain--> software ping-pong buffer
  *   (2 x 640 packed 80-byte records) --main loop--> multi-block writes
  *   (CMD25) to a fresh 0:/LOGnnnnn.BIN on FAT32, one file per logging
  *   session (next unused number, never overwritten/appended). After
  *   IDLE_FLUSH_MS (2 s) without a frame the partial buffer still in RAM is
  *   flushed and synced, so quiet sessions don't hold data in RAM only.
  *
  * Ping-pong contract (producer = ISR, consumer = app_loop):
  *   - Capacity 2 x 640 = 1280 records (102,400 B); a full half is 51,200 B
  *     = 100 whole 512-byte sectors (one aligned CMD25 stream when no idle
  *     flush wrote a prefix first).
  *   - A per-half watermark tracks which records are already on the card,
  *     so idle and full flushes never write a record twice and the file
  *     stays one linear stream (flush order fixed by a PRIMASK snapshot).
  *   - All three FDCAN IT0 lines run at NVIC priority (0, 0) with BASEPRI
  *     untouched, so the producer can never be preempted by itself:
  *     single-writer state, no critical sections needed.
  *   - Overflow policy: drop-newest + `loss` counter (split into RAM
  *     overflow vs HW-FIFO overrun). Both halves full is impossible while
  *     app_loop keeps up (that is the definition of not keeping up), so
  *     the flag never wraps into double-bookkeeping.
  *   - f_sync() every 4th full flush (SD_SYNC_EVERY) and after every idle
  *     flush: with continuous traffic a power cut can lose up to ~200 KiB,
  *     with a quiet bus at most the last 2 s.
  *
  * Record layout (raw binary, little-endian, packed, 80 bytes):
  *     offset  size  field
  *     0       8     timestamp_us   receive time in microseconds: FDCAN
  *                                     hardware RX timestamp (1 us at
  *                                     1 Mbit/s) anchored to the SysTick ms
  *                                     boundary, relative to the start of
  *                                     this logging session (button press)
  *     8       4     id             arbitration ID (standard / extended)
  *     12      1     dlc            payload byte count (0..64)
  *     13      1     bus_id         1, 2 or 3 (source FDCAN)
  *     14      1     brs            FD bit-rate-switch flag (0/1)
  *     15      64    data           CAN FD payload
  *     79      1     is_rtr         remote frame flag
  */

#include <stdint.h>

/**
 * @brief One logged CAN FD frame. 80 bytes, packed, no padding.
 */
typedef struct __attribute__((packed))
{
    uint64_t timestamp_us;  /* 0-7   */
    uint32_t id;            /* 8-11  */
    uint8_t  dlc;           /* 12    */
    uint8_t  bus_id;        /* 13    */
    uint8_t  brs;           /* 14    */
    uint8_t  data[64];      /* 15-78 */
    uint8_t  is_rtr;        /* 79    */
} CanLogRecord;             /* 80 bytes total */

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
 * @brief Arm the FDCAN receivers (bus monitoring + standby dummy-consumer
 *        mode) and enter APP_MODE_STANDBY. Does not touch SPI/SD/FatFs.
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
 *        Handles button debounce and mode toggles, flushing full ping-pong
 *        halves to SD, error auto-retry, mode detection (idle vs running),
 *        LED patterns and the 2 s UART status report. Never blocks except
 *        for the flush itself.
 */
void app_loop(void);

#endif /* APP_H */
