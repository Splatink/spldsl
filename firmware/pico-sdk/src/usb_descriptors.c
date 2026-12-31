/*
 * USB descriptors for SPLDSL Pico firmware.
 * - Master (SPLDSL_IS_MASTER=1): CDC-ACM 0 ("SPLDSL CLI")
 * - Slave  (SPLDSL_IS_MASTER=0): Composite CDC-ACM 0 ("SPLDSL CLI") + CDC-NCM 0 ("SPLDSL USB Ethernet")
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "pico/unique_id.h"
#include "tusb.h"

#ifndef USBD_VID
#define USBD_VID (0x2E8A) // Raspberry Pi
#endif

#if CFG_TUD_NCM
#define USBD_PID      (0x000D)
#define USBD_PRODUCT  "SPLDSL CPE Modem"
#else
#define USBD_PID      (0x000C)
#define USBD_PRODUCT  "SPLDSL Modem"
#endif

#ifndef USBD_MANUFACTURER
#define USBD_MANUFACTURER "Raspberry Pi"
#endif

#define USBD_CONFIGURATION_DESCRIPTOR_ATTRIBUTE (0)
#define USBD_MAX_POWER_MA (250)

#define USBD_ITF_CDC_0    (0) // interfaces 0, 1
#if CFG_TUD_NCM
#define USBD_ITF_NCM_0    (2) // interfaces 2, 3
#define USBD_ITF_MAX      (4)
#define USBD_DESC_LEN     (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_CDC_NCM_DESC_LEN)
#else
#define USBD_ITF_MAX      (2)
#define USBD_DESC_LEN     (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
#endif

#define USBD_CDC_0_EP_CMD (0x81)
#define USBD_CDC_0_EP_OUT (0x02)
#define USBD_CDC_0_EP_IN  (0x82)

#define USBD_NCM_0_EP_NOTIF (0x83)
#define USBD_NCM_0_EP_OUT   (0x04)
#define USBD_NCM_0_EP_IN    (0x84)

#define USBD_CDC_CMD_MAX_SIZE    (8)
#define USBD_CDC_IN_OUT_MAX_SIZE (64)

enum {
    USBD_STR_0 = 0x00,
    USBD_STR_MANUF,
    USBD_STR_PRODUCT,
    USBD_STR_SERIAL,
    USBD_STR_CDC_0,
#if CFG_TUD_NCM
    USBD_STR_NCM_0,
    USBD_STR_NCM_MAC,
#endif
};

static const tusb_desc_device_t usbd_desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USBD_VID,
    .idProduct = USBD_PID,
    .bcdDevice = 0x0200,
    .iManufacturer = USBD_STR_MANUF,
    .iProduct = USBD_STR_PRODUCT,
    .iSerialNumber = USBD_STR_SERIAL,
    .bNumConfigurations = 1,
};

static const uint8_t usbd_desc_cfg[USBD_DESC_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, USBD_ITF_MAX, USBD_STR_0, USBD_DESC_LEN,
        USBD_CONFIGURATION_DESCRIPTOR_ATTRIBUTE, USBD_MAX_POWER_MA),

    TUD_CDC_DESCRIPTOR(USBD_ITF_CDC_0, USBD_STR_CDC_0, USBD_CDC_0_EP_CMD,
        USBD_CDC_CMD_MAX_SIZE, USBD_CDC_0_EP_OUT, USBD_CDC_0_EP_IN, USBD_CDC_IN_OUT_MAX_SIZE),

#if CFG_TUD_NCM
    TUD_CDC_NCM_DESCRIPTOR(USBD_ITF_NCM_0, USBD_STR_NCM_0, USBD_STR_NCM_MAC,
        USBD_NCM_0_EP_NOTIF, 64, USBD_NCM_0_EP_OUT, USBD_NCM_0_EP_IN, 64, CFG_TUD_NET_MTU),
#endif
};

static char usbd_serial_str[PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1];
#if CFG_TUD_NCM
static char usbd_ncm_mac_str[13];
extern uint8_t tud_network_mac_address[6];
#endif

static const char *const usbd_desc_str[] = {
    [USBD_STR_MANUF]   = USBD_MANUFACTURER,
    [USBD_STR_PRODUCT] = USBD_PRODUCT,
    [USBD_STR_SERIAL]  = usbd_serial_str,
    [USBD_STR_CDC_0]   = "SPLDSL CLI",
#if CFG_TUD_NCM
    [USBD_STR_NCM_0]   = "SPLDSL USB Ethernet",
    [USBD_STR_NCM_MAC] = usbd_ncm_mac_str,
#endif
};

const uint8_t *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&usbd_desc_device;
}

const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return usbd_desc_cfg;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    static uint16_t desc_str[32 + 1];

    if (!usbd_serial_str[0]) {
        pico_get_unique_board_id_string(usbd_serial_str, sizeof(usbd_serial_str));
    }
#if CFG_TUD_NCM
    if (!usbd_ncm_mac_str[0]) {
        snprintf(usbd_ncm_mac_str, sizeof(usbd_ncm_mac_str),
                 "%02X%02X%02X%02X%02X%02X",
                 tud_network_mac_address[0], tud_network_mac_address[1],
                 tud_network_mac_address[2], tud_network_mac_address[3],
                 tud_network_mac_address[4], tud_network_mac_address[5]);
    }
#endif

    uint8_t len = 0;
    if (index == USBD_STR_0) {
        desc_str[1] = 0x0409;
        len = 1;
    } else {
        if (index >= sizeof(usbd_desc_str) / sizeof(usbd_desc_str[0]) || !usbd_desc_str[index]) {
            return NULL;
        }
        const char *str = usbd_desc_str[index];
        for (len = 0; len < 31 && str[len]; ++len) {
            desc_str[1 + len] = (uint16_t)str[len];
        }
    }

    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return desc_str;
}
