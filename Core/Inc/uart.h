#ifndef UART_H
#define UART_H

#include <stdint.h>

void ChunkTransfer(void);
void UART_SendRaw(const void *data, uint16_t length);
void UART_Printf(const char *fmt, ...);

#endif /* UART_H */