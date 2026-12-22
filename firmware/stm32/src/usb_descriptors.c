/* USB descriptors: one CDC ACM port (IAD), full speed, self-powered (J4's VBUS feeds only the sense divider;
 * the board runs from J1, HW-5).  VID:PID in board.h (a test ID, for development only); serial number = the
 * 96-bit device UID. */
#include <string.h>

#include "board.h"
#include "stm32g4xx.h"
#include "tusb.h"

static const tusb_desc_device_t desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, /* IAD, as the USB spec asks for a CDC function with an IAD */
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = USB_BCD_DEVICE,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

const uint8_t *tud_descriptor_device_cb(void)
{
    return (const uint8_t *)&desc_device;
}

enum { ITF_CDC = 0, ITF_CDC_DATA, ITF_TOTAL };
#define EP_CDC_NOTIF 0x81
#define EP_CDC_OUT   0x02
#define EP_CDC_IN    0x82
#define CONFIG_LEN   (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)

static const uint8_t desc_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_TOTAL, 0, CONFIG_LEN, TUSB_DESC_CONFIG_ATT_SELF_POWERED, 0),
    TUD_CDC_DESCRIPTOR(ITF_CDC, 4, EP_CDC_NOTIF, 16, EP_CDC_OUT, EP_CDC_IN, 64),
};

const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
    (void)index;
    return desc_config;
}

static const char *const strings[] = {
    NULL, /* 0: language (0x0409) */
    USB_MANUFACTURER,
    USB_PRODUCT,
    NULL, /* 3: serial number from the UID */
    USB_PRODUCT, /* 4: the CDC interface */
};

static uint16_t desc_str[33];

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    uint32_t n = 0;
    if (index == 0) {
        desc_str[1] = 0x0409;
        n = 1;
    } else if (index == 3) {
        static const char hex[] = "0123456789ABCDEF";
        const uint32_t uid[3] = {*(const uint32_t *)UID_BASE, *(const uint32_t *)(UID_BASE + 4u),
                                 *(const uint32_t *)(UID_BASE + 8u)};
        for (int w = 2; w >= 0; w--)
            for (int s = 28; s >= 0; s -= 4)
                desc_str[1 + n++] = (uint16_t)hex[(uid[w] >> s) & 0xFu];
    } else if (index < sizeof(strings) / sizeof(strings[0])) {
        const char *s = strings[index];
        n = (uint32_t)strlen(s);
        if (n > 32u)
            n = 32u;
        for (uint32_t i = 0; i < n; i++)
            desc_str[1 + i] = (uint16_t)s[i];
    } else {
        return NULL;
    }
    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2u * n + 2u));
    return desc_str;
}
