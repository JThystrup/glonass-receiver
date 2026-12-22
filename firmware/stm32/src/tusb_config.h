/* TinyUSB 0.21.0 configuration: one CDC ACM function on the STM32G4's FS device controller (stm32_fsdev). */
#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#define CFG_TUSB_MCU        OPT_MCU_STM32G4
#define CFG_TUSB_OS         OPT_OS_NONE
#define CFG_TUSB_DEBUG      0
#define BOARD_TUD_RHPORT    0
#define CFG_TUD_ENABLED     1
#define CFG_TUD_MAX_SPEED   OPT_MODE_FULL_SPEED
#define CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_ALIGN  __attribute__((aligned(4)))

#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_CDC         1
#define CFG_TUD_MSC         0
#define CFG_TUD_HID         0
#define CFG_TUD_MIDI        0
#define CFG_TUD_VENDOR      0
#define CFG_TUD_CDC_NOTIFY  1
/* FIFOs: FPGA -> PC bursts (the BIOS banner, NMEA epochs) wait in the 4 KiB link queue and this FIFO; PC -> FPGA
 * waits here while the link queue is full (the endpoint then NAKs the host: no loss) */
#define CFG_TUD_CDC_RX_BUFSIZE 512
#define CFG_TUD_CDC_TX_BUFSIZE 1024
#define CFG_TUD_CDC_RX_EPSIZE  64
#define CFG_TUD_CDC_TX_EPSIZE  64
/* nothing is written while the port is closed, and a new host should not get the old host's bytes */
#define CFG_TUD_CDC_TX_PERSISTENT 0
#define CFG_TUD_CDC_RX_PERSISTENT 0

#endif
