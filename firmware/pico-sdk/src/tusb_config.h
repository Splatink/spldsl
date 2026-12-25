#ifndef _SPLDSL_TUSB_CONFIG_H
#define _SPLDSL_TUSB_CONFIG_H

#include "pico/stdio_usb.h"

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE)

#ifndef CFG_TUSB_OS
#define CFG_TUSB_OS             (OPT_OS_PICO)
#endif

// Dual CDC: CDC 0 = "SPLDSL CLI" (pico_stdio_usb), CDC 1 = "SPLDSL Data" (COBS binary sideband)
#define CFG_TUD_CDC             (2)

#ifndef CFG_TUD_CDC_RX_BUFSIZE
#define CFG_TUD_CDC_RX_BUFSIZE  (512)
#endif
#ifndef CFG_TUD_CDC_TX_BUFSIZE
#define CFG_TUD_CDC_TX_BUFSIZE  (512)
#endif
#ifndef CFG_TUD_CDC_EP_BUFSIZE
#define CFG_TUD_CDC_EP_BUFSIZE  (64)
#endif

#define CFG_TUD_VENDOR          (0)

#endif
