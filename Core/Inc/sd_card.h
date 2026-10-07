#ifndef SD_CARD_H
#define SD_CARD_H

/**
  * @file    sd_card.h
  * @brief   SD card block device in SPI mode, built on top of spi_dma.
  *
  * Supports SDSC (byte addressed) and SDHC/SDXC (block addressed) cards.
  * All transfers go through the SPI3 DMA driver; this module never blocks
  * longer than the timeouts it passes down plus the card's own busy time.
  *
  * Ownership: single foreground caller (the FatFs disk I/O layer runs in
  * thread context only, _FS_REENTRANT == 0).
  */

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    SD_OK = 0U,
    SD_ERR_PARAM,      /* Invalid argument (NULL buffer, zero count, out of range) */
    SD_ERR_NO_CARD,    /* Card did not answer CMD0 / not initialised */
    SD_ERR_CMD,        /* Card returned an error flag in R1 */
    SD_ERR_TIMEOUT,    /* No answer, missing data token or card stayed busy */
    SD_ERR_TOKEN,      /* Card returned a data error token instead of 0xFE */
    SD_ERR_RESPONSE,   /* Unexpected response bytes (CMD8/CMD58/CSD) */
    SD_ERR_WRITE,      /* Card rejected the data block */
    SD_ERR_SPI         /* Low level SPI DMA transfer failed */
} Sd_Status;

typedef struct
{
    uint32_t sector_count;  /* Number of 512 byte sectors */
    uint32_t sector_size;   /* Always 512 for SD cards */
    uint8_t  version;       /* 1 = SDv1 (byte addressed), 2 = SDv2 */
    bool     high_capacity; /* true = SDHC/SDXC (block addressed) */
} Sd_CardInfo;

/**
  * @brief  Power up the card and put it in SPI transfer state.
  * @note   Performs the full CMD0/CMD8/ACMD41/CMD58/CMD9 sequence.
  * @retval SD_OK when the card is usable
  */
Sd_Status Sd_Init(void);

/* True after a successful Sd_Init(). */
bool Sd_IsReady(void);

/* Pointer to the card info of the last successful init, NULL when not ready. */
const Sd_CardInfo *Sd_GetCardInfo(void);

/**
  * @brief  Read count sectors into buff.
  * @note   count == 1 uses CMD17; count >= 2 streams the run with CMD18
  *         and stops it with CMD12 (one command round trip for the whole
  *         call instead of one per sector).
  * @param  buff: destination, must hold count * 512 bytes
  * @param  sector: first LBA
  * @param  count: number of sectors (>= 1)
  */
Sd_Status Sd_ReadSectors(uint8_t *buff, uint32_t sector, uint32_t count);

/**
  * @brief  Write count sectors from buff.
  * @note   count == 1 uses CMD24; count >= 2 streams the run with CMD25
  *         (after a best-effort ACMD23 pre-erase so the card erases during
  *         the write instead of on demand) and ends with a stop tran token.
  * @param  buff: source, must hold count * 512 bytes
  * @param  sector: first LBA
  * @param  count: number of sectors (>= 1)
  */
Sd_Status Sd_WriteSectors(const uint8_t *buff, uint32_t sector, uint32_t count);

/* Short, statically allocated description of a Sd_Status value for logging. */
const char *Sd_StatusText(Sd_Status status);

/**
  * @brief  Result of the most recent Sd_Init()/Sd_ReadSectors()/Sd_WriteSectors().
  * @note   Written from foreground context only; kept so the FatFs layer can
  *         report why disk_initialize()/disk_read()/disk_write() reported a
  *         failure without having to thread the status back through diskio.
  * @retval last status, SD_ERR_NO_CARD before the first call
  */
Sd_Status Sd_LastStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* SD_CARD_H */
