#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdbool.h>
#include <stdint.h>

bool usb_cdc_init(void);
void usb_cdc_task(void);
int32_t usb_cdc_read_char(void);
bool usb_cdc_write(const char *data, uint16_t length);

#endif
