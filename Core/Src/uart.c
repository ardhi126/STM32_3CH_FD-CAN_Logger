#include "uart.h"
#include "main.h"
#include "stm32g4xx_hal_uart.h"
#include <stdarg.h>
#include <stdio.h>

extern UART_HandleTypeDef hlpuart1;

#define TX_BUF_SIZE 1024

/*** RingBuffer for uart, only accept per bytes data ***/
uint8_t tx_buffer[TX_BUF_SIZE];
volatile uint16_t tx_head = 0;       
volatile uint16_t tx_tail = 0;       
volatile uint16_t tx_sending = 0; 
volatile uint8_t dma_busy = 0; 
/*********-----------*********/


void ChunkTransfer(void) 
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (tx_head == tx_tail) {
        dma_busy = 0; // Buffer is empty, hardware can go idle
        __set_PRIMASK(primask);
        return;
    }

    /* Calculate contiguous bytes available to send */
    if (tx_head > tx_tail) {
        tx_sending = tx_head - tx_tail;
    } else {
        /* Data wraps around, send only up to the end of the array first */
        tx_sending = TX_BUF_SIZE - tx_tail; 
    }

    /* Send the buffer to uart peripheral using DMA */
    if (HAL_UART_Transmit_DMA(&hlpuart1, &tx_buffer[tx_tail], tx_sending) != HAL_OK) {
        dma_busy = 0;
    }
    __set_PRIMASK(primask);
}

static void UART_StartTransfer(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!dma_busy) {
        dma_busy = 1;
        ChunkTransfer();
    }
    __set_PRIMASK(primask);
}

void UART_SendRaw(const void *data, uint16_t length)
{
    const uint8_t *bytes = (const uint8_t *)data;

    if ((bytes == NULL) || (length == 0U)) {
        return;
    }

    for (uint16_t i = 0U; i < length; i++) {
        uint16_t next_head = (tx_head + 1U) & (TX_BUF_SIZE - 1U);

        if (next_head == tx_tail) {
            break;
        }

        tx_buffer[tx_head] = bytes[i];
        tx_head = next_head;
    }

    UART_StartTransfer();
}

void UART_Printf(const char *fmt, ...)
{
    char buffer[192];
    va_list args;
    int length;

    if (fmt == NULL) {
        return;
    }

    va_start(args, fmt);
    length = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (length <= 0) {
        return;
    }

    if ((size_t)length >= sizeof(buffer)) {
        length = (int)sizeof(buffer) - 1; /* output was truncated by vsnprintf */
    }

    UART_SendRaw(buffer, (uint16_t)length);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1) {
        /* Advance the tail pointer by the amount of data that being sent */
        tx_tail = (tx_tail + tx_sending) & (TX_BUF_SIZE - 1);
        
        /* Automatically trigger the next transfer if more data is waiting */
        ChunkTransfer(); 
    }
}