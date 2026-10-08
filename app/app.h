#ifndef APP_H
#define APP_H

/**
  * @file    app.h
  * @brief   Main application: 3-channel CAN logger to a raw .bin file on SD.
  *
  * Data flow (receive is interrupt driven - the G4 HW RX FIFO is only 3
  * elements, so it is drained into the software buffer on every interrupt):
  *     FDCAN message RAM (RX FIFO 0)  --ISR-->  ping-pong buffer  --main-->  raw .bin
  *
  * Every RX FIFO 0 interrupt (FDCAN1/2/3 IT0, all priority 0,0) drains all
  * pending frames out of the 3-slot HW FIFO into the 1280-frame software
  * ping-pong buffer (2 x 640). When a half is full the ISR flags it and
  * starts filling the other half; the main loop flushes full halves to the
  * SD card in a single f_write() (raw copy of the packed record structs - no
  * text, no formatting). The flush bulk streams as multi-sector CMD25
  * writes; the non-aligned head/tail is merged by FatFs through its 512 B
  * per-file window. f_sync() runs every SD_SYNC_EVERY flushes (a power cut
  * can lose the last ~198 KiB of the log), see app.c.
  *
  * Software buffer contract (the ping-pong):
  *   - capacity   2 * 640 = 1280 records (CanLogRecord, 79 B each)
  *   - producer   RX FIFO 0 ISRs (shared single-writer: all three IT0 lines
  *                run at the same priority, so none can preempt another)
  *   - consumer   app_loop() in thread mode
  *   - overflow   drop-newest + count in s_loss_total (reported as "loss")
  *
  * Every boot deletes the previous log file (no file numbering): exactly one
  * file, CANLOG.BIN, is created fresh on "0:".
  *
  * Record layout (raw binary, little-endian, packed, 79 bytes):
  *     offset  size  field
  *     0       8     timestamp_us   HAL_GetTick()*1000 at receive (pseudo-us)
  *     8       4     id             arbitration ID (standard / extended)
  *     12      1     dlc            payload byte count (0..64)
  *     13      1     bus_id         1, 2 or 3 (source FDCAN)
  *     14      64    data           CAN FD payload
  *     78      1     is_rtr         remote frame flag
  *
  * Ownership: thread-mode consumer + ISR producer (single main thread, no
  * re-entrancy on the consumer side). No allocation - all state, the
  * FATFS/FIL objects and both ping-pong halves are static.
  */

#include <stdint.h>

typedef struct __attribute__((packed))
{
    uint64_t timestamp_us;  /* 0-7   */
    uint32_t id;            /* 8-11  */
    uint8_t  dlc;           /* 12    */
    uint8_t  bus_id;        /* 13    */
    uint8_t  data[64];      /* 14-77 */
    uint8_t  is_rtr;        /* 78    */
} CanLogRecord;             /* 79 bytes total */

/* Boot-time setup: LED schedule, all three FDCANs (accept-all into RX FIFO 0,
   started, RX FIFO 0 interrupts armed) and the SD log file (mount + fresh
   CANLOG.BIN). Call once from main() after all MX_*_Init(). */
void app_init(void);

/* Main loop body: flush full ping-pong halves to the SD card (the RX ISRs
   fill them), keep the LED heartbeat and rate-limit a status line. Call as
   often as possible; never blocks longer than one SD flush. */
void app_loop(void);

#endif /* APP_H */