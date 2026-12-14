#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdbool.h>
#include <stdint.h>

#define USB_CDC_STATUS_CHANNEL_COUNT 3U
/* 6-byte header + 15-byte global payload + 3 x 7-byte channel payload. */
#define USB_CDC_STATUS_FRAME_SIZE 42U

typedef enum
{
    USB_CDC_STATUS_BUS_DISABLED = 0,
    USB_CDC_STATUS_BUS_ACTIVE,
    USB_CDC_STATUS_BUS_WARNING,
    USB_CDC_STATUS_BUS_ERROR_PASSIVE,
    USB_CDC_STATUS_BUS_OFF,
    USB_CDC_STATUS_BUS_READ_ERROR
} Usb_CdcBusState;

typedef struct
{
    uint8_t mode;
    uint32_t frame_total;
    uint32_t byte_total;
    uint16_t loss_ram;
    uint16_t loss_fifo;
    uint16_t write_errors;
    uint32_t bus_frames[USB_CDC_STATUS_CHANNEL_COUNT];
    uint16_t bus_rate[USB_CDC_STATUS_CHANNEL_COUNT];
    Usb_CdcBusState bus_state[USB_CDC_STATUS_CHANNEL_COUNT];
} Usb_CdcStatus;

bool usb_cdc_init(void);
void usb_cdc_task(void);
int32_t usb_cdc_read_char(void);
bool usb_cdc_write(const void *data, uint16_t length);
bool usb_cdc_send_status(const Usb_CdcStatus *status);

#endif
