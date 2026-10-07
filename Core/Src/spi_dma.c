#include "spi_dma.h"
#include "main.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_spi.h"

/**
  * @file    spi_dma.c
  * @brief   Low level SPI3 + DMA driver with an interrupt driven ready flag.
  *
  * Transfers are started with HAL_SPI_TransmitReceive_DMA() and finished when
  * the SPI DMA completion callback raises the ready flag, so the caller spends
  * its wait time sleeping on a flag instead of polling the SPI peripheral.
  */

extern SPI_HandleTypeDef hspi3;

/* 1 = driver can start a new transfer, 0 = transfer in flight.
   Written from foreground and interrupt context, hence volatile. */
static volatile uint8_t s_ready = 1U;
/* Error captured from HAL_SPI_ErrorCallback() while a transfer was in flight. */
static volatile uint8_t s_xfer_error = 0U;

/* CubeMX-generated SPI3 prescaler for the runtime (FAST) clock, captured from
   hspi3.Init.BaudRatePrescaler on the first clock switch (SpiDma_SetClock()).
   A separate valid flag (not a 0U sentinel) distinguishes "not captured yet"
   from a legitimate /2 prescaler, whose HAL value SPI_BAUDRATEPRESCALER_2 is
   0x00000000. */
static uint32_t s_presc_fast = 0U;
static bool s_presc_fast_valid = false;

/* Substitute buffers for NULL arguments, owned by this module. */
static uint8_t s_tx_dummy[SPI_DMA_XFER_MAX_LEN]; /* constant 0xFF after init */
static uint8_t s_rx_dummy[SPI_DMA_XFER_MAX_LEN]; /* written by DMA, never read */

void SpiDma_Init(void)
{
    uint16_t i;

    for (i = 0U; i < SPI_DMA_XFER_MAX_LEN; i++)
    {
        s_tx_dummy[i] = 0xFFU;
    }

    s_xfer_error = 0U;
    s_ready = 1U;

    /* Leave the card deselected while the bus is idle. */
    SpiDma_Deselect();
}

bool SpiDma_IsReady(void)
{
    return (s_ready != 0U);
}

SpiDma_Status SpiDma_WaitReady(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (s_ready == 0U)
    {
        if ((HAL_GetTick() - start) > timeout_ms)
        {
            return SPI_DMA_ERR_TIMEOUT;
        }
    }

    return SPI_DMA_OK;
}

/* SPI3 baud prescalers against the 160 MHz APB clock:
   - SLOW: maximum prescaler (/256) = 625 kHz, the slowest SPI3 can run.
     Used for the SD identification phase (the SD spec asks for <= 400 kHz,
     625 kHz is the closest achievable here and is proven with this card).
   - FAST: the prescaler CubeMX generates from the .ioc (SPI3.BaudRate
     Prescaler) into hspi3.Init.BaudRatePrescaler inside MX_SPI3_Init(). It is
     captured once on the first clock switch, so the runtime rate is a single
     .ioc edit plus CubeMX regeneration - no separate define to keep in sync
     with the generated code. */
#define SPI_DMA_PRESC_SLOW      SPI_BAUDRATEPRESCALER_256

SpiDma_Status SpiDma_SetClock(SpiDma_Clock clock)
{
    /* Only the foreground reconfigures the peripheral, and only when idle:
       s_ready covers our own DMA transfers, the HAL state check catches a
       handle left BUSY by an earlier timeout/abort path. */
    if ((s_ready == 0U) || (HAL_SPI_GetState(&hspi3) != HAL_SPI_STATE_READY))
    {
        return SPI_DMA_ERR_BUSY;
    }

    /* Capture the CubeMX-generated runtime prescaler exactly once, on the
       first switch that still finds it in the handle. SetClock() is the only
       writer of hspi3.Init.BaudRatePrescaler besides MX_SPI3_Init(), so the
       first call always sees the .ioc value - whether or not SpiDma_Init()
       ran earlier in the boot sequence. The != SLOW check stops a capture
       that would otherwise grab the /256 leftovers after the identification
       phase (e.g. when Sd_Init() re-inits the driver mid-sequence). */
    if (!s_presc_fast_valid && (hspi3.Init.BaudRatePrescaler != SPI_DMA_PRESC_SLOW))
    {
        s_presc_fast = hspi3.Init.BaudRatePrescaler;
        s_presc_fast_valid = true;
    }

    /* s_presc_fast is only zero when no capture ever happened (degenerate
       .ioc settings such as /256, i.e. FAST == SLOW); fall back to the
       historical 20 MHz default instead of writing 0 (= /2, 80 MHz). */
    hspi3.Init.BaudRatePrescaler = (clock == SPI_DMA_CLK_FAST)
                                 ? (s_presc_fast_valid ? s_presc_fast : SPI_BAUDRATEPRESCALER_8)
                                 : SPI_DMA_PRESC_SLOW;

    /* HAL_SPI_Init() disables SPE, rewrites CR1/CR2 and leaves the handle at
       HAL_SPI_STATE_READY. It skips HAL_SPI_MspInit() because the state is
       READY rather than RESET, so GPIO, NVIC and the linked DMA handles stay
       untouched; the next HAL_SPI_TransmitReceive_DMA() enables SPE again. */
    if (HAL_SPI_Init(&hspi3) != HAL_OK)
    {
        return SPI_DMA_ERR_TRANSFER;
    }

    return SPI_DMA_OK;
}

void SpiDma_Select(void)
{
    HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET);
}

void SpiDma_Deselect(void)
{
    HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
}

SpiDma_Status SpiDma_Transfer(const uint8_t *tx, uint8_t *rx, uint16_t length,
                              uint32_t timeout_ms)
{
    HAL_StatusTypeDef hal;
    const uint8_t *tx_buf;
    uint8_t *rx_buf;
    uint32_t start;

    if (length == 0U)
    {
        return SPI_DMA_OK;
    }

    if (tx == NULL)
    {
        if (length > SPI_DMA_XFER_MAX_LEN)
        {
            return SPI_DMA_ERR_PARAM;
        }
        tx_buf = s_tx_dummy;
    }
    else
    {
        tx_buf = tx;
    }

    if (rx == NULL)
    {
        if (length > SPI_DMA_XFER_MAX_LEN)
        {
            return SPI_DMA_ERR_PARAM;
        }
        rx_buf = s_rx_dummy;
    }
    else
    {
        rx_buf = rx;
    }

    if (s_ready == 0U)
    {
        return SPI_DMA_ERR_BUSY;
    }

    /* Claim the driver before touching the peripheral: only the thread that
       raised s_ready may start the next transfer. */
    s_ready = 0U;
    s_xfer_error = 0U;

    hal = HAL_SPI_TransmitReceive_DMA(&hspi3, tx_buf, rx_buf, length);
    if (hal != HAL_OK)
    {
        s_ready = 1U;
        return (hal == HAL_BUSY) ? SPI_DMA_ERR_BUSY : SPI_DMA_ERR_TRANSFER;
    }

    start = HAL_GetTick();
    while (s_ready == 0U)
    {
        if ((HAL_GetTick() - start) > timeout_ms)
        {
            (void)HAL_SPI_Abort(&hspi3);

            /* The abort completion callback raises the ready flag again. */
            start = HAL_GetTick();
            while ((s_ready == 0U) && ((HAL_GetTick() - start) <= 10U))
            {
            }
            if (s_ready == 0U)
            {
                s_ready = 1U;
            }
            return SPI_DMA_ERR_TIMEOUT;
        }
    }

    if (s_xfer_error != 0U)
    {
        return SPI_DMA_ERR_TRANSFER;
    }

    return SPI_DMA_OK;
}

/* Full duplex transfer finished: RX DMA raised the completion interrupt. */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI3)
    {
        s_ready = 1U;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI3)
    {
        s_xfer_error = 1U;
        s_ready = 1U;
    }
}

void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI3)
    {
        s_ready = 1U;
    }
}
