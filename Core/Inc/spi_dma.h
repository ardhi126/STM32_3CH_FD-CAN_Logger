#ifndef SPI_DMA_H
#define SPI_DMA_H

/**
  * @file    spi_dma.h
  * @brief   Low level blocking-over-DMA driver for the SD-card SPI port (SPI3).
  *
  * The driver keeps a "ready" flag that is only ever raised from interrupt
  * context (SPI DMA callbacks). A transfer is started by the foreground task
  * only after the ready flag has been claimed, so a single caller owns the
  * bus for the whole CS-asserted transaction.
  *
  * Concurrency / ownership:
  *   - Foreground (thread) context owns CS and is the only caller of
  *     SpiDma_Transfer().
  *   - DMA/SPI interrupt context only sets s_ready / s_xfer_error (volatile).
  *   - No allocation, no formatting and no logging inside this module.
  */

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
  * Maximum number of bytes that may be transferred when tx and/or rx is NULL.
  * NULL buffers are substituted with internal dummy buffers of this size.
  */
#define SPI_DMA_XFER_MAX_LEN    512U

typedef enum
{
    SPI_DMA_OK = 0U,       /* Transfer finished and no error was reported */
    SPI_DMA_ERR_PARAM,     /* NULL buffer longer than the dummy buffer, or bad length */
    SPI_DMA_ERR_BUSY,      /* Previous DMA transfer still in flight */
    SPI_DMA_ERR_TIMEOUT,   /* Completion flag not raised within the given timeout */
    SPI_DMA_ERR_TRANSFER   /* HAL reported a SPI/DMA error for this transfer */
} SpiDma_Status;

/* Initialise the DMA handles, CS idle level and the 0xFF dummy transmit pattern.
   Safe to call more than once; does not touch the SPI3 clock. The runtime
   (FAST) prescaler is captured from hspi3.Init.BaudRatePrescaler on the first
   SpiDma_SetClock() call. Returns after the driver reports ready. */
void SpiDma_Init(void);

/* True when no transfer is in flight and the driver can accept a new one. */
bool SpiDma_IsReady(void);

/* Poll until the driver becomes ready. Returns SPI_DMA_ERR_TIMEOUT on expiry. */
SpiDma_Status SpiDma_WaitReady(uint32_t timeout_ms);

/* Runtime SPI3 clock selection: SLOW is fixed in spi_dma.c; FAST follows the
   CubeMX-generated prescaler (captured on the first clock switch). */
typedef enum
{
    SPI_DMA_CLK_SLOW = 0U,  /* card identification clock (slowest SPI3 can run) */
    SPI_DMA_CLK_FAST = 1U   /* runtime clock, follows the CubeMX .ioc prescaler */
} SpiDma_Clock;

/* Switch the SPI3 baud-rate prescaler at runtime. Foreground context only,
   and only while no transfer is in flight. Leaves SPE cleared; the next
   SpiDma_Transfer() re-enables the peripheral itself (HAL_SPI_TransmitReceive_
   DMA does it), so no other follow-up is required. Returns SPI_DMA_ERR_BUSY
   when the driver or the HAL handle is not idle, SPI_DMA_ERR_TRANSFER when
   HAL_SPI_Init() rejected the reconfiguration. */
SpiDma_Status SpiDma_SetClock(SpiDma_Clock clock);

/* Chip-select helpers (SD_CS on PD2), active low. */
void SpiDma_Select(void);
void SpiDma_Deselect(void);

/**
  * @brief  Full duplex transfer using SPI3 TX/RX DMA.
  * @param  tx: bytes to clock out, or NULL to clock out 0xFF
  * @param  rx: buffer for received bytes, or NULL to discard them
  * @param  length: number of bytes (0 returns SPI_DMA_OK immediately)
  * @param  timeout_ms: maximum time to wait for the DMA completion callback
  * @retval SPI_DMA_OK when the transfer completed without error
  */
SpiDma_Status SpiDma_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t length,
                              uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* SPI_DMA_H */
