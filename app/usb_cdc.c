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

bool usb_cdc_write(const char *data, uint16_t length)
{
    uint16_t i;
    const uint16_t used =
        (uint16_t)((s_tx_head - s_tx_tail) & (USB_CDC_TX_QUEUE_SIZE - 1U));

    if ((data == NULL) || (length == 0U) ||
        (length > (USB_CDC_TX_QUEUE_SIZE - 1U - used)))
    {
        return false;
    }

    for (i = 0U; i < length; i++)
    {
        s_tx_queue[s_tx_head] = (uint8_t)data[i];
        s_tx_head = (uint16_t)((s_tx_head + 1U) & (USB_CDC_TX_QUEUE_SIZE - 1U));
    }
    return true;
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
