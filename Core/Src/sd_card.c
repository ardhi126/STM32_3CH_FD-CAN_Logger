#include "sd_card.h"
#include "spi_dma.h"
#include "uart.h"
#include "main.h"
#include "stm32g4xx_hal.h"

/**
  * @file    sd_card.c
  * @brief   SD card (SPI mode) command and block layer on top of spi_dma.
  *
  * Command sequence used during Sd_Init():
  *   CMD0 (idle) -> CMD8 (v2 check) -> ACMD41 (poll ready) -> CMD58 (OCR/CCS)
  *   -> CMD16 (512 byte blocks, byte addressed cards only) -> CMD9 (CSD size)
  *
  * Data phases: single-sector calls use CMD17/CMD24 (one command per 512
  * byte sector); two or more sectors use CMD18/CMD25 multi-block, which
  * removes the per-sector command round trip, lets the card pipeline reads
  * and - via a best-effort ACMD23 pre-erase ahead of CMD25 - lets it erase
  * during the write instead of on demand. At the fast runtime clock
  * (the CubeMX-generated SPI3 prescaler) one 512 byte block crosses the
  * wire in ~0.2 ms at the default 20 Mbit/s.
  */

#define SD_CMD0_RETRIES         10U
#define SD_INIT_TIMEOUT_MS      1500U  /* ACMD41 polling window */
#define SD_TOKEN_TIMEOUT_MS     150U   /* wait for 0xFE data token */
#define SD_BUSY_TIMEOUT_MS      300U   /* card busy after a write */
#define SD_XFER_TIMEOUT_MS      500U   /* one DMA chunk (512 B ~0.2 ms at the default 20 Mbit/s; ~7 ms at the init clock) */

#define SD_R1_IDLE              0x01U
#define SD_R1_ILLEGAL_CMD       0x04U
#define SD_TOKEN_DATA           0xFEU
#define SD_TOKEN_DATA_MULTI     0xFCU   /* CMD25: data block token */
#define SD_TOKEN_STOP_TRAN      0xFDU   /* CMD25: stop tran token */

/* Multi-sector I/O from this count up. Below it the extra CMD12 framing of
   the multi-block path costs as much wire time as the per-sector commands
   it replaces, so single-sector protocol stays in use for count == 1. */
#define SD_MULTI_MIN_COUNT      2U

/**
  * Init sequence trace on the LPUART1 debug UART. Same drain rule as the test
  * suite: the 1024 byte log ring empties at ~11.5 byte/ms, so each line is
  * followed by 20 ms of slack. UART_Printf() does not append a terminator,
  * so CRLF is sent explicitly. Only Sd_Init() uses this, once per boot.
  */
#define SD_LOG(...)             do { UART_Printf(__VA_ARGS__);         \
                                    UART_SendRaw("\r\n", 2U);         \
                                    HAL_Delay(20U); } while (0)

static Sd_CardInfo s_card;
static bool s_ready = false;
static Sd_Status s_last_status = SD_ERR_NO_CARD;

static Sd_Status sd_init_impl(void);
static Sd_Status sd_read_csd(void);
static Sd_Status sd_wait_token(uint8_t token, uint32_t timeout_ms);
static Sd_Status sd_wait_not_busy(uint32_t timeout_ms);
static Sd_Status sd_read_sector(uint8_t *buff, uint32_t lba);
static Sd_Status sd_write_sector(const uint8_t *buff, uint32_t lba);

/* Clock one byte, 0xFF on MOSI. */
static SpiDma_Status sd_byte(uint8_t *rx)
{
    return SpiDma_Transfer(NULL, rx, 1U, SD_XFER_TIMEOUT_MS);
}

/* LBA to card address: SDHC/SDXC are block addressed, SDSC byte addressed. */
static uint32_t sd_addr(uint32_t lba)
{
    return s_card.high_capacity ? lba : (lba * 512U);
}

/**
  * @brief  Send a command frame and collect its response.
  * @note   Leaves the chip select asserted so the caller can continue with a
  *         data phase; deassert it when the whole operation is finished.
  * @param  resp_len: number of response bytes to store (R1 plus trailing ones)
  */
static Sd_Status sd_command(uint8_t index, uint32_t arg, uint8_t crc,
                            uint8_t *resp, uint8_t resp_len)
{
    uint8_t frame[6];
    uint8_t rx[6];
    uint8_t r1 = 0xFFU;
    uint8_t value = 0xFFU;
    uint8_t i;

    if ((resp == NULL) || (resp_len == 0U))
    {
        return SD_ERR_PARAM;
    }

    frame[0] = (uint8_t)(0x40U | (index & 0x3FU));
    frame[1] = (uint8_t)(arg >> 24);
    frame[2] = (uint8_t)(arg >> 16);
    frame[3] = (uint8_t)(arg >> 8);
    frame[4] = (uint8_t)arg;
    frame[5] = crc;

    SpiDma_Select();

    /* A busy card (DO held low) does not latch a command frame, so the frame
       is dropped and the scan below would mistake its busy 0x00 for a perfect
       R1. Wait for DO high before every command - except CMD12, which is
       injected into an active read stream where a not-busy poll would eat the
       streamed data. */
    if ((index != 12U) && (sd_wait_not_busy(SD_BUSY_TIMEOUT_MS) != SD_OK))
    {
        SpiDma_Deselect();
        return SD_ERR_TIMEOUT;
    }

    if (SpiDma_Transfer(frame, rx, 6U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SpiDma_Deselect();
        return SD_ERR_SPI;
    }

    /* CMD12 (stop transmission) is answered with one stuff byte ahead of the
       R1 (elm-chan, "How to Use MMC/SDC", multiple block read). Discard it so
       the scan below lands on the real response and not a leftover data byte. */
    if (index == 12U)
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            SpiDma_Deselect();
            return SD_ERR_SPI;
        }
    }

    /* The card drives R1 within 1..16 clocks after the last command byte. */
    for (i = 0U; i < 16U; i++)
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            SpiDma_Deselect();
            return SD_ERR_SPI;
        }
        if ((value & 0x80U) == 0U)
        {
            r1 = value;
            break;
        }
    }

    if (i == 16U)
    {
        SpiDma_Deselect();
        return SD_ERR_TIMEOUT;
    }

    resp[0] = r1;
    for (i = 1U; i < resp_len; i++)
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            SpiDma_Deselect();
            return SD_ERR_SPI;
        }
        resp[i] = value;
    }

    return SD_OK;
}

/* Same as sd_command() for commands that have no data phase: toggles CS off. */
static Sd_Status sd_r1_cmd(uint8_t index, uint32_t arg, uint8_t crc, uint8_t *r1)
{
    Sd_Status st = sd_command(index, arg, crc, r1, 1U);

    SpiDma_Deselect();
    return st;
}

/* Clock until the expected data token appears (CS stays asserted). */
static Sd_Status sd_wait_token(uint8_t token, uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint8_t value = 0xFFU;

    do
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            return SD_ERR_SPI;
        }
        if (value == token)
        {
            return SD_OK;
        }
        if ((value & 0x80U) == 0U)
        {
            /* Any byte with bit 7 clear is an error/status token, not data. */
            return SD_ERR_TOKEN;
        }
    } while ((HAL_GetTick() - start) < timeout_ms);

    return SD_ERR_TIMEOUT;
}

/**
  * @brief  Clock 0xFF until the card releases busy (CS stays asserted).
  * @note   Separate from sd_wait_token(): here 0x00 is the busy signal
  *         itself, not an error token, so only 0xFF ends the wait.
  */
static Sd_Status sd_wait_not_busy(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint8_t value = 0xFFU;

    do
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            return SD_ERR_SPI;
        }
        if (value == 0xFFU)
        {
            return SD_OK;
        }
    } while ((HAL_GetTick() - start) < timeout_ms);

    return SD_ERR_TIMEOUT;
}

/**
  * @brief  Best-effort ACMD23 pre-erase ahead of CMD25.
  * @note   ACMD23 tells the card how many blocks are coming so it erases
  *         them during the write instead of on demand - most of the
  *         multi-millisecond per-sector busy time is erase time. The
  *         command is optional, so every rejection is silently ignored and
  *         the write simply runs without pre-erase. CMD55 -> ACMD uses the
  *         same CS-toggling sequence Sd_Init() already proved on this card.
  */
static void sd_preease(uint32_t count)
{
    uint8_t r1 = 0xFFU;
    uint8_t r2 = 0xFFU;
    Sd_Status st;

    st = sd_r1_cmd(55U, 0U, 0x01U, &r1);
    if (st != SD_OK)
    {
        return;
    }
    if ((r1 & 0xFEU) != 0U)
    {
        return;
    }
    st = sd_r1_cmd(23U, count, 0x01U, &r2);
    (void)st;
}

/**
  * @brief  Best-effort CMD12 before deasserting CS when a CMD18 stream
  *         fails mid-way, so the card does not stay in multi-block read
  *         state. sd_r1_cmd() deasserts CS whatever happens.
  */
static void sd_read_abort(void)
{
    uint8_t r1 = 0xFFU;

    (void)sd_r1_cmd(12U, 0U, 0x01U, &r1);
}

/**
  * @brief  Best-effort stop-tran token plus bounded busy drain before
  *         deasserting CS when a CMD25 stream fails mid-way (the write
  *         counterpart of CMD12; SPI multi-block writes end with 0xFD).
  */
static void sd_write_abort(void)
{
    uint8_t stop = SD_TOKEN_STOP_TRAN;
    uint8_t dummy = 0xFFU;

    (void)SpiDma_Transfer(&stop, &dummy, 1U, SD_XFER_TIMEOUT_MS);
    (void)sd_wait_not_busy(SD_BUSY_TIMEOUT_MS);
    SpiDma_Deselect();
}

/* Extract bits [msb:lsb] of a big-endian 128 bit CSD (bit 127 = MSB).
   Bit 127 is the MSB of csd[0] and bit 0 the LSB of csd[15], so bit i lives
   in byte (127 - i) >> 3 at position i & 7. */
static uint32_t sd_csd_bits(const uint8_t *csd, int msb, int lsb)
{
    uint32_t value = 0U;
    int i;

    for (i = msb; i >= lsb; i--)
    {
        value = (value << 1) | ((uint32_t)((csd[(127 - i) >> 3] >> (i & 7)) & 0x01U));
    }

    return value;
}

/* Decode CSD v1.0 / v2.0 into a 512 byte sector count. */
static Sd_Status sd_parse_csd(const uint8_t *csd)
{
    uint32_t structure = sd_csd_bits(csd, 127, 126);

    if (structure == 1U)
    {
        /* CSD v2.0 (SDHC/SDXC): capacity = (C_SIZE + 1) * 512 KiB */
        uint32_t c_size = sd_csd_bits(csd, 69, 48);
        s_card.sector_count = (c_size + 1U) * 1024U;
    }
    else if (structure == 0U)
    {
        /* CSD v1.0 (SDSC) */
        uint32_t read_bl_len = sd_csd_bits(csd, 83, 80);
        uint32_t c_size      = sd_csd_bits(csd, 73, 62);
        uint32_t c_size_mult = sd_csd_bits(csd, 49, 47);

        if (read_bl_len < 9U)
        {
            return SD_ERR_RESPONSE;
        }
        s_card.sector_count = ((c_size + 1U) << (c_size_mult + 2U)) << (read_bl_len - 9U);
    }
    else
    {
        return SD_ERR_RESPONSE;
    }

    if (s_card.sector_count == 0U)
    {
        return SD_ERR_RESPONSE;
    }

    return SD_OK;
}

static Sd_Status sd_read_csd(void)
{
    uint8_t csd[16];
    uint8_t crc[2];
    uint8_t r1 = 0xFFU;
    Sd_Status st;

    st = sd_command(9U, 0U, 0x01U, &r1, 1U);
    if ((st != SD_OK) || ((r1 & 0xFEU) != 0U))
    {
        SpiDma_Deselect();
        SD_LOG("[SD] CMD9 R1=0x%02X st=%d", (unsigned)r1, (int)st);
        return (st == SD_OK) ? SD_ERR_CMD : st;
    }

    st = sd_wait_token(SD_TOKEN_DATA, SD_TOKEN_TIMEOUT_MS);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        SD_LOG("[SD] CMD9 data token st=%d", (int)st);
        return st;
    }

    if (SpiDma_Transfer(NULL, csd, 16U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SpiDma_Deselect();
        SD_LOG("[SD] CSD read DMA failed");
        return SD_ERR_SPI;
    }
    if (SpiDma_Transfer(NULL, crc, 2U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SpiDma_Deselect();
        SD_LOG("[SD] CSD CRC read DMA failed");
        return SD_ERR_SPI;
    }

    SpiDma_Deselect();

    SD_LOG("[SD] CSD %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X",
           (unsigned)csd[0], (unsigned)csd[1], (unsigned)csd[2], (unsigned)csd[3],
           (unsigned)csd[4], (unsigned)csd[5], (unsigned)csd[6], (unsigned)csd[7],
           (unsigned)csd[8], (unsigned)csd[9], (unsigned)csd[10], (unsigned)csd[11],
           (unsigned)csd[12], (unsigned)csd[13], (unsigned)csd[14], (unsigned)csd[15]);

    return sd_parse_csd(csd);
}

/* Full power-up and identification sequence. Records nothing itself; the
   public Sd_Init() wrapper below stores the result in s_last_status. */
static Sd_Status sd_init_impl(void)
{
    uint8_t r[5] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
    uint8_t r1 = 0xFFU;
    Sd_Status st = SD_ERR_NO_CARD;
    uint32_t start;
    uint8_t i;
    uint16_t tries = 0U;
    uint32_t acmd_arg;

    s_ready = false;
    s_card.sector_count = 0U;
    s_card.sector_size = 0U;
    s_card.version = 0U;
    s_card.high_capacity = false;

    SpiDma_Init();
    SpiDma_Deselect();
    HAL_Delay(2U); /* minimum 1 ms after power up */

    SD_LOG("[SD] init begin, SPI3 %s",
           SpiDma_IsReady() ? "idle" : "busy");

    /* >= 74 clocks with CS high before the first command */
    if (SpiDma_Transfer(NULL, NULL, 10U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SD_LOG("[SD] preamble DMA failed");
        return SD_ERR_SPI;
    }

    /* CMD0: reset into idle state */
    for (i = 0U; i < SD_CMD0_RETRIES; i++)
    {
        st = sd_r1_cmd(0U, 0U, 0x95U, &r1);
        if ((st == SD_OK) && (r1 == SD_R1_IDLE))
        {
            break;
        }
        SpiDma_Deselect();
        HAL_Delay(10U);
    }
    if (!((st == SD_OK) && (r1 == SD_R1_IDLE)))
    {
        SD_LOG("[SD] CMD0 fail st=%d r1=0x%02X", (int)st, (unsigned)r1);
        return SD_ERR_NO_CARD;
    }
    SD_LOG("[SD] CMD0 idle ok after %u tries", (unsigned)(i + 1U));

    /* CMD8: interface condition, echo back 0x000001AA on SDv2 cards */
    st = sd_command(8U, 0x1AAU, 0x87U, r, 5U);
    SpiDma_Deselect();
    SD_LOG("[SD] CMD8 st=%d r1=0x%02X echo %02X %02X %02X %02X",
           (int)st, (unsigned)r[0], (unsigned)r[1], (unsigned)r[2],
           (unsigned)r[3], (unsigned)r[4]);
    if (st != SD_OK)
    {
        return st;
    }
    if ((r[0] & SD_R1_ILLEGAL_CMD) != 0U)
    {
        s_card.version = 1U; /* SDv1 / MMC card */
        SD_LOG("[SD] card is SDv1/MMC (no CMD8 echo)");
    }
    else
    {
        if ((r[2] != 0x00U) || (r[3] != 0x01U) || (r[4] != 0xAAU))
        {
            SD_LOG("[SD] CMD8 echo mismatch");
            return SD_ERR_RESPONSE;
        }
        s_card.version = 2U;
        SD_LOG("[SD] card is SDv2");
    }

    /* ACMD41: poll until the card leaves idle state */
    acmd_arg = (s_card.version == 2U) ? 0x40000000UL : 0UL; /* HCS when v2 */
    start = HAL_GetTick();
    do
    {
        tries++;
        st = sd_r1_cmd(55U, 0U, 0x01U, &r1);
        if ((st == SD_OK) && ((r1 == 0U) || (r1 == SD_R1_IDLE)))
        {
            st = sd_r1_cmd(41U, acmd_arg, 0x01U, &r1);
            if ((st == SD_OK) && (r1 == 0U))
            {
                break;
            }
        }
        HAL_Delay(10U);
    } while ((HAL_GetTick() - start) < SD_INIT_TIMEOUT_MS);

    SD_LOG("[SD] ACMD41 st=%d r1=0x%02X after %u tries, %lu ms",
           (int)st, (unsigned)r1, (unsigned)tries,
           (unsigned long)(HAL_GetTick() - start));
    if (!((st == SD_OK) && (r1 == 0U)))
    {
        return SD_ERR_TIMEOUT;
    }

    /* CMD58: OCR, CCS (bit 30) selects block addressing */
    st = sd_command(58U, 0U, 0x01U, r, 5U);
    SpiDma_Deselect();
    SD_LOG("[SD] CMD58 st=%d r1=0x%02X ocr %02X %02X %02X %02X",
           (int)st, (unsigned)r[0], (unsigned)r[1], (unsigned)r[2],
           (unsigned)r[3], (unsigned)r[4]);
    if (st != SD_OK)
    {
        return st;
    }
    if (r[0] != 0U)
    {
        SD_LOG("[SD] CMD58 R1 not zero");
        return SD_ERR_RESPONSE;
    }
    s_card.high_capacity = ((r[1] & 0x40U) != 0U);
    SD_LOG("[SD] addressing: %s", s_card.high_capacity ? "block (SDHC)" : "byte (SDSC)");

    /* Byte addressed cards need the block length forced to 512 bytes */
    if (!s_card.high_capacity)
    {
        st = sd_r1_cmd(16U, 512U, 0x01U, &r1);
        SD_LOG("[SD] CMD16 st=%d r1=0x%02X", (int)st, (unsigned)r1);
        if ((st != SD_OK) || (r1 != 0U))
        {
            return (st == SD_OK) ? SD_ERR_CMD : st;
        }
    }

    /* CMD9: capacity from CSD */
    st = sd_read_csd();
    if (st != SD_OK)
    {
        SD_LOG("[SD] CSD fail %d", (int)st);
        return st;
    }
    SD_LOG("[SD] CSD ok, %lu sectors", (unsigned long)s_card.sector_count);

    s_card.sector_size = 512U;
    s_ready = true;

    return SD_OK;
}

Sd_Status Sd_Init(void)
{
    Sd_Status st;

    /* Identification runs at the slowest SPI3 clock: the SD spec asks for
       <= 400 kHz until the card leaves idle, and 625 kHz (max prescaler) is
       the closest this bus can do. A failed switch means the handle is not
       idle, so refuse to talk to the card at the fast CubeMX default instead of
       failing obscurely inside CMD0. The fast CubeMX default is restored
       unconditionally afterwards, so neither success nor failure leaves the
       bus running at the init clock. */
    if (SpiDma_SetClock(SPI_DMA_CLK_SLOW) != SPI_DMA_OK)
    {
        SD_LOG("[SD] slow clock switch failed, aborting init");
        s_last_status = SD_ERR_SPI;
        return SD_ERR_SPI;
    }

    st = sd_init_impl();

    if (SpiDma_SetClock(SPI_DMA_CLK_FAST) != SPI_DMA_OK)
    {
        SD_LOG("[SD] fast clock switch failed, bus left at init clock");
    }

    s_last_status = st;
    return st;
}

Sd_Status Sd_LastStatus(void)
{
    return s_last_status;
}

bool Sd_IsReady(void)
{
    return s_ready;
}

const Sd_CardInfo *Sd_GetCardInfo(void)
{
    return s_ready ? &s_card : NULL;
}

/**
  * @brief  Multi-block read: CMD18, count blocks, CMD12.
  * @note   The CMD12 frame must be the very first thing clocked out after
  *         the last block's CRC - polling even one byte there would let
  *         the card start the next block. That is exactly how SdFat and
  *         the Arduino SD stack terminate CMD18. Mid-stream failures go
  *         through sd_read_abort() so the card is left out of multi-block
  *         read state before CS rises.
  * @param  buff: destination, count * 512 bytes
  */
static Sd_Status sd_read_multi(uint8_t *buff, uint32_t lba, uint32_t count)
{
    uint8_t crc[2];
    uint8_t r1 = 0xFFU;
    uint32_t i;
    Sd_Status st;

    st = sd_command(18U, sd_addr(lba), 0x01U, &r1, 1U);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        return st;
    }
    if ((r1 & 0xFEU) != 0U)
    {
        SpiDma_Deselect();
        return SD_ERR_CMD;
    }

    for (i = 0U; i < count; i++)
    {
        /* Idle gap bytes (0xFF) may precede each data token. */
        st = sd_wait_token(SD_TOKEN_DATA, SD_TOKEN_TIMEOUT_MS);
        if (st != SD_OK)
        {
            sd_read_abort();
            return st;
        }
        if (SpiDma_Transfer(NULL, buff + (i * 512U), 512U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
        {
            sd_read_abort();
            return SD_ERR_SPI;
        }
        /* Two dummy CRC bytes clock the block out; SPI CRC is not checked. */
        if (SpiDma_Transfer(NULL, crc, 2U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
        {
            sd_read_abort();
            return SD_ERR_SPI;
        }
    }

    st = sd_command(12U, 0U, 0x01U, &r1, 1U); /* CS stays low on success */
    if (st == SD_OK)
    {
        st = sd_wait_not_busy(SD_BUSY_TIMEOUT_MS); /* R1b tail, usually idle */
        SpiDma_Deselect();
    }
    if (st != SD_OK)
    {
        return st;
    }
    if ((r1 & 0xFEU) != 0U)
    {
        return SD_ERR_CMD;
    }
    return SD_OK;
}

static Sd_Status sd_read_sector(uint8_t *buff, uint32_t lba)
{
    uint8_t crc[2];
    uint8_t r1 = 0xFFU;
    Sd_Status st;

    st = sd_command(17U, sd_addr(lba), 0x01U, &r1, 1U);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        return st;
    }
    if (r1 != 0U)
    {
        SpiDma_Deselect();
        return SD_ERR_CMD;
    }

    st = sd_wait_token(SD_TOKEN_DATA, SD_TOKEN_TIMEOUT_MS);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        return st;
    }

    if (SpiDma_Transfer(NULL, buff, 512U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SpiDma_Deselect();
        return SD_ERR_SPI;
    }
    /* Two dummy CRC bytes clock the block out; SPI data CRC is not checked. */
    if (SpiDma_Transfer(NULL, crc, 2U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        SpiDma_Deselect();
        return SD_ERR_SPI;
    }

    SpiDma_Deselect();
    return SD_OK;
}

/**
  * @brief  Send one data block of an open write command (CS asserted).
  * @note   Shared by CMD24 (token 0xFE) and CMD25 (token 0xFC): token,
  *         512 bytes, CRC, data response token, then the card's busy
  *         drain. Leaves CS asserted; the caller deasserts.
  */
static Sd_Status sd_write_block(uint8_t token, const uint8_t *buff)
{
    uint8_t crc[2] = {0xFFU, 0xFFU};
    uint8_t dummy = 0xFFU;
    uint8_t value = 0xFFU;
    uint8_t i;
    bool accepted = false;

    /* The card only accepts a data packet when it is not busy; Arduino's
       writeData() waits here too. The previous block left DO high, so this is
       normally one byte, but it closes the race with a late busy flag. */
    if (sd_wait_not_busy(SD_BUSY_TIMEOUT_MS) != SD_OK)
    {
        return SD_ERR_TIMEOUT;
    }

    if (SpiDma_Transfer(&token, &dummy, 1U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        return SD_ERR_SPI;
    }
    if (SpiDma_Transfer(buff, NULL, 512U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        return SD_ERR_SPI;
    }
    if (SpiDma_Transfer(crc, NULL, 2U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        return SD_ERR_SPI;
    }

    /* Data response token: xxx00101 accepted, xxx01011 CRC error, xxx01101 error */
    for (i = 0U; i < 8U; i++)
    {
        if (sd_byte(&value) != SPI_DMA_OK)
        {
            return SD_ERR_SPI;
        }
        if ((value & 0x1FU) == 0x05U)
        {
            accepted = true;
            break;
        }
        if (((value & 0x1FU) == 0x0BU) || ((value & 0x1FU) == 0x0DU))
        {
            return SD_ERR_WRITE;
        }
    }
    if (!accepted)
    {
        return SD_ERR_TIMEOUT;
    }

    /* Busy flag: MISO held low while the card programs the block */
    return sd_wait_not_busy(SD_BUSY_TIMEOUT_MS);
}

static Sd_Status sd_write_sector(const uint8_t *buff, uint32_t lba)
{
    uint8_t r1 = 0xFFU;
    Sd_Status st;

    st = sd_command(24U, sd_addr(lba), 0x01U, &r1, 1U);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        return st;
    }
    if (r1 != 0U)
    {
        SpiDma_Deselect();
        return SD_ERR_CMD;
    }

    st = sd_write_block(SD_TOKEN_DATA, buff);
    SpiDma_Deselect();
    return st;
}

/**
  * @brief  Multi-block write: ACMD23 pre-erase, CMD25, count 0xFC blocks,
  *         stop-tran token, busy drain.
  * @note   Every block is drained (inside sd_write_block) before the next
  *         token goes out, matching the sequence Sd2Card/SdFat use.
  *         Mid-stream failures go through sd_write_abort() so the card
  *         gets a stop-tran token before CS rises.
  * @param  buff: source, count * 512 bytes
  */
static Sd_Status sd_write_multi(const uint8_t *buff, uint32_t lba, uint32_t count)
{
    uint8_t stop = SD_TOKEN_STOP_TRAN;
    uint8_t dummy = 0xFFU;
    uint8_t r1 = 0xFFU;
    uint32_t i;
    Sd_Status st;

    sd_preease(count);

    st = sd_command(25U, sd_addr(lba), 0x01U, &r1, 1U);
    if (st != SD_OK)
    {
        SpiDma_Deselect();
        return st;
    }
    if ((r1 & 0xFEU) != 0U)
    {
        SpiDma_Deselect();
        return SD_ERR_CMD;
    }

    for (i = 0U; i < count; i++)
    {
        st = sd_write_block(SD_TOKEN_DATA_MULTI, buff + (i * 512U));
        if (st != SD_OK)
        {
            sd_write_abort();
            return st;
        }
    }

    /* Stop tran token, then drain the tail of the final programming. The
       preceding wait matches Arduino's writeStop(): the last block drain has
       normally already cleared busy, so this is one byte. */
    (void)sd_wait_not_busy(SD_BUSY_TIMEOUT_MS);
    if (SpiDma_Transfer(&stop, &dummy, 1U, SD_XFER_TIMEOUT_MS) != SPI_DMA_OK)
    {
        sd_write_abort();
        return SD_ERR_SPI;
    }
    st = sd_wait_not_busy(SD_BUSY_TIMEOUT_MS);
    SpiDma_Deselect();
    return st;
}

Sd_Status Sd_ReadSectors(uint8_t *buff, uint32_t sector, uint32_t count)
{
    uint32_t i;

    if ((buff == NULL) || (count == 0U))
    {
        s_last_status = SD_ERR_PARAM;
        return SD_ERR_PARAM;
    }
    if (!s_ready)
    {
        s_last_status = SD_ERR_NO_CARD;
        return SD_ERR_NO_CARD;
    }
    if ((sector + count) > s_card.sector_count)
    {
        s_last_status = SD_ERR_PARAM;
        return SD_ERR_PARAM;
    }

    if (count >= SD_MULTI_MIN_COUNT)
    {
        s_last_status = sd_read_multi(buff, sector, count);
        return s_last_status;
    }

    for (i = 0U; i < count; i++)
    {
        Sd_Status st = sd_read_sector(buff + (i * 512U), sector + i);

        if (st != SD_OK)
        {
            s_last_status = st;
            return st;
        }
    }

    s_last_status = SD_OK;
    return SD_OK;
}

Sd_Status Sd_WriteSectors(const uint8_t *buff, uint32_t sector, uint32_t count)
{
    uint32_t i;

    if ((buff == NULL) || (count == 0U))
    {
        s_last_status = SD_ERR_PARAM;
        return SD_ERR_PARAM;
    }
    if (!s_ready)
    {
        s_last_status = SD_ERR_NO_CARD;
        return SD_ERR_NO_CARD;
    }
    if ((sector + count) > s_card.sector_count)
    {
        s_last_status = SD_ERR_PARAM;
        return SD_ERR_PARAM;
    }

    if (count >= SD_MULTI_MIN_COUNT)
    {
        s_last_status = sd_write_multi(buff, sector, count);
        return s_last_status;
    }

    for (i = 0U; i < count; i++)
    {
        Sd_Status st = sd_write_sector(buff + (i * 512U), sector + i);

        if (st != SD_OK)
        {
            s_last_status = st;
            return st;
        }
    }

    s_last_status = SD_OK;
    return SD_OK;
}

const char *Sd_StatusText(Sd_Status status)
{
    switch (status)
    {
        case SD_OK:            return "OK";
        case SD_ERR_PARAM:     return "ERR_PARAM";
        case SD_ERR_NO_CARD:   return "ERR_NO_CARD";
        case SD_ERR_CMD:       return "ERR_CMD";
        case SD_ERR_TIMEOUT:   return "ERR_TIMEOUT";
        case SD_ERR_TOKEN:     return "ERR_TOKEN";
        case SD_ERR_RESPONSE:  return "ERR_RESPONSE";
        case SD_ERR_WRITE:     return "ERR_WRITE";
        case SD_ERR_SPI:       return "ERR_SPI_DMA";
        default:               return "ERR_UNKNOWN";
    }
}
