#include "usb_cdc.h"

#include "main.h"
#include "tusb.h"

#include <string.h>

#define USB_CDC_TX_QUEUE_SIZE 1024U

_Static_assert((USB_CDC_TX_QUEUE_SIZE & (USB_CDC_TX_QUEUE_SIZE - 1U)) == 0U,
               "USB CDC TX queue size must be a power of two");

static uint8_t s_tx_queue[USB_CDC_TX_QUEUE_SIZE];
static uint16_t s_tx_head;
static uint16_t s_tx_tail;
static uint16_t s_status_sequence;

static void usb_cdc_store_u16_le(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
}

static void usb_cdc_store_u32_le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8);
    destination[2] = (uint8_t)(value >> 16);
    destination[3] = (uint8_t)(value >> 24);
}

static const tusb_desc_device_t s_device_descriptor = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0xCafe,
    .idProduct = 0x4010,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1
};

enum
{
    ITF_NUM_CDC = 0,
    ITF_NUM_CDC_DATA,
    ITF_NUM_TOTAL
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t s_configuration_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN,
                          0U, 100),
    TUD_CDC_DESCRIPTOR(ITF_NUM_CDC, 4, 0x81, 8, 0x02, 0x82, 64)
};

bool usb_cdc_init(void)
{
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_status_sequence = 0U;
    HAL_NVIC_SetPriority(USB_HP_IRQn, 5U, 0U);
    HAL_NVIC_SetPriority(USB_LP_IRQn, 5U, 0U);
    return tusb_init();
}

void usb_cdc_task(void)
{
    uint32_t available;
    uint32_t contiguous;
    uint32_t sent;

    tud_task();

    if (!tud_cdc_n_ready(0U) || (s_tx_head == s_tx_tail))
    {
        return;
    }

    available = (s_tx_head >= s_tx_tail)
                    ? (uint32_t)(s_tx_head - s_tx_tail)
                    : (uint32_t)(USB_CDC_TX_QUEUE_SIZE - s_tx_tail);
    contiguous = available;
    sent = tud_cdc_n_write(0U, &s_tx_queue[s_tx_tail], contiguous);
    s_tx_tail = (uint16_t)((s_tx_tail + sent) & (USB_CDC_TX_QUEUE_SIZE - 1U));
    (void)tud_cdc_n_write_flush(0U);
}

int32_t usb_cdc_read_char(void)
{
    return tud_cdc_n_read_char(0U);
}

bool usb_cdc_write(const void *data, uint16_t length)
{
    uint16_t i;
    const uint8_t *bytes = (const uint8_t *)data;
    const uint16_t used =
        (uint16_t)((s_tx_head - s_tx_tail) & (USB_CDC_TX_QUEUE_SIZE - 1U));

    if ((bytes == NULL) || (length == 0U) ||
        (length > (USB_CDC_TX_QUEUE_SIZE - 1U - used)))
    {
        return false;
    }

    for (i = 0U; i < length; i++)
    {
        s_tx_queue[s_tx_head] = bytes[i];
        s_tx_head = (uint16_t)((s_tx_head + 1U) & (USB_CDC_TX_QUEUE_SIZE - 1U));
    }
    return true;
}

bool usb_cdc_send_status(const Usb_CdcStatus *status)
{
    uint8_t frame[USB_CDC_STATUS_FRAME_SIZE];
    uint16_t offset = 0U;
    uint32_t i;

    if ((status == NULL) || !tud_cdc_n_ready(0U))
    {
        return false;
    }

    frame[offset++] = 0x43U;
    frame[offset++] = 0x53U;
    frame[offset++] = 1U;
    frame[offset++] = USB_CDC_STATUS_FRAME_SIZE;
    usb_cdc_store_u16_le(&frame[offset], s_status_sequence++);
    offset += 2U;
    frame[offset++] = status->mode;
    usb_cdc_store_u32_le(&frame[offset], status->frame_total);
    offset += 4U;
    usb_cdc_store_u32_le(&frame[offset], status->byte_total);
    offset += 4U;
    usb_cdc_store_u16_le(&frame[offset], status->loss_ram);
    offset += 2U;
    usb_cdc_store_u16_le(&frame[offset], status->loss_fifo);
    offset += 2U;
    usb_cdc_store_u16_le(&frame[offset], status->write_errors);
    offset += 2U;

    for (i = 0U; i < USB_CDC_STATUS_CHANNEL_COUNT; i++)
    {
        usb_cdc_store_u32_le(&frame[offset], status->bus_frames[i]);
        offset += 4U;
        usb_cdc_store_u16_le(&frame[offset], status->bus_rate[i]);
        offset += 2U;
        frame[offset++] = (uint8_t)status->bus_state[i];
    }

    _Static_assert(sizeof(frame) == USB_CDC_STATUS_FRAME_SIZE,
                   "status frame must match its wire length");
    return (offset == sizeof(frame)) && usb_cdc_write(frame, sizeof(frame));
}

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)&s_device_descriptor;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    return (index == 0U) ? s_configuration_descriptor : NULL;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    static const char *const strings[] = {
        "\x09\x04",
        "STM32 CAN Logger",
        "STM32 3CH CAN Logger",
        "0001",
        "CAN Logger CDC"
    };
    static uint16_t descriptor[32];
    uint16_t length;
    uint16_t i;

    (void)langid;
    if (index >= (sizeof(strings) / sizeof(strings[0])))
    {
        return NULL;
    }

    if (index == 0U)
    {
        descriptor[0] = (uint16_t)((TUSB_DESC_STRING << 8) | 4U);
        descriptor[1] = 0x0409U;
        return descriptor;
    }

    length = (uint16_t)strlen(strings[index]);
    if (length > 31U)
    {
        length = 31U;
    }
    for (i = 0U; i < length; i++)
    {
        descriptor[1U + i] = (uint8_t)strings[index][i];
    }
    descriptor[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2U * (length + 1U)));
    return descriptor;
}
