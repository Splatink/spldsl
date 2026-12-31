#ifndef _SPLDSL_TUSB_CONFIG_H
#define _SPLDSL_TUSB_CONFIG_H

#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE)

#ifndef CFG_TUSB_OS
#define CFG_TUSB_OS             (OPT_OS_PICO)
#endif

#ifndef CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_SECTION
#endif

#ifndef CFG_TUSB_MEM_ALIGN
#define CFG_TUSB_MEM_ALIGN      __attribute__((aligned(4)))
#endif

#ifndef CFG_TUD_ENDPOINT0_SIZE
#define CFG_TUD_ENDPOINT0_SIZE  (64)
#endif

// USB device:
// - CDC 0 (ACM): "SPLDSL CLI" (Cisco IOS-like serial console) on both Master and Slave
// - CDC-NCM 0:   "SPLDSL USB Ethernet" (LAN Ethernet interface) on Slave CPE
#define CFG_TUD_CDC             (1)
#if defined(SPLDSL_IS_MASTER) && (SPLDSL_IS_MASTER == 0)
#define CFG_TUD_NCM             (1)
#define CFG_TUD_NCM_IN_NTB_MAX_SIZE   (2048)
#define CFG_TUD_NCM_OUT_NTB_MAX_SIZE  (2048)
#define CFG_TUD_NCM_IN_NTB_N          (2)
#define CFG_TUD_NCM_OUT_NTB_N         (2)
#else
#define CFG_TUD_NCM             (0)
#endif
#define CFG_TUD_ECM_RNDIS       (0)
#define CFG_TUD_VENDOR          (0)

#ifndef CFG_TUD_CDC_RX_BUFSIZE
#define CFG_TUD_CDC_RX_BUFSIZE  (512)
#endif
#ifndef CFG_TUD_CDC_TX_BUFSIZE
#define CFG_TUD_CDC_TX_BUFSIZE  (2048)
#endif
#ifndef CFG_TUD_CDC_EP_BUFSIZE
#define CFG_TUD_CDC_EP_BUFSIZE  (64)
#endif

#endif
