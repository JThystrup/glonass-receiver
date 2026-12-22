/* Carrier Rev D, U11 STM32G474CEU6 (UFQFPN-48; or the STM32G473CEU6, same pinout, no HRTIM: FW-13; the first
 * board carries the G473).  Pins as in the schematic, hardware/carrier/glonass_carrier.kicad_sch:
 *
 *   pin  port  net                      use
 *    5   PF0   /MCU/MCU_HSE             HSE bypass input: MCU_CLK_19M2 from ECP5 ball A3 through R51 33R (FW-8)
 *    7   PG10  /MCU/MCU_NRST            NRST: C73 100 nF, J5 pin 10
 *   12   PA4   /MCU/MCU_NSS_M           SPI1_NSS  (AF5) <- ECP5 D4 via R52 33R; R50 2.2k pull-up to +3V3_DIG
 *   13   PA5   /MCU/MCU_SCK_M           SPI1_SCK  (AF5) <- ECP5 E4 via R53 33R
 *   14   PA6   /MCU/MCU_MISO_M          SPI1_MISO (AF5) -> ECP5 A4 via R54 33R
 *   15   PA7   /MCU/MCU_MOSI_M          SPI1_MOSI (AF5) <- ECP5 B3 via R55 33R
 *   30   PA8   /MCU/MCU_VBUS_SENSE      J4 VBUS through R59 100k / R60 100k (2.5 V with a host): GPIO input
 *   31   PA9   /MCU/MCU_PA9             UCPD1_DBCC1, R61 100k to GND: leave analog (FW-13)
 *   32   PA10  GND                      UCPD1_DBCC2 tied to GND: never an output (FW-13)
 *   33   PA11  /MCU/USB_DM              J4 D- (through the D3 ESD array)
 *   34   PA12  /MCU/USB_DP              J4 D+ (internal 1.5k pull-up, USB_BCDR.DPPU)
 *   36   PA13  /MCU/MCU_SWDIO           J5 pin 2
 *   37   PA14  /MCU/MCU_SWCLK           J5 pin 4
 *   41   PB3   /MCU/MCU_SWO             J5 pin 6
 *   46   PB8   /MCU/MCU_BOOT0           BOOT0: R57 10k to GND, TP11 (strap high for the ROM DFU bootloader)
 *   42   PB4   EXP_PB4  (J6 pin 33)     UCPD1_CC2 -- dead-battery pull-down until PWR_CR3.UCPD_DBDIS (FW-13)
 *   44   PB6   EXP_PB6  (J6 pin 35)     UCPD1_CC1 -- likewise
 *   expansion J6: PA0..PA3 pins 29..32, PB4..PB7 pins 33..36, PB10 pin 38, PB11 pin 40 (left analog)
 *   no LED on the MCU; PC13-15, PF1, PC4, PB0-2, PB9, PB12-15, PC6, PC10-11, PA15 unconnected
 * Supply: VDD / VBAT on +3V3_DIG, VDDA / VREF+ on +3V3_VDDA (FB6): the MCU only runs while J1 (FT2232H) is
 * enumerated or R8 is shorted (HW-5).  J4 is a USB-C receptacle wired as a sink (R56 / R58 5.1k Rd on CC1 / CC2);
 * its VBUS feeds only the sense divider and D3. */
#ifndef STM32_BOARD_H
#define STM32_BOARD_H

#define PIN_SPI_NSS   4u  /* GPIOA */
#define PIN_SPI_SCK   5u  /* GPIOA */
#define PIN_SPI_MISO  6u  /* GPIOA */
#define PIN_SPI_MOSI  7u  /* GPIOA */
#define PIN_VBUS      8u  /* GPIOA */
#define PIN_USB_DM    11u /* GPIOA */
#define PIN_USB_DP    12u /* GPIOA */
#define AF_SPI1       5u

/* DMAMUX request lines (RM0440 Table 91 "DMAMUX: assignment of multiplexer inputs to resources") */
#define DMAREQ_SPI1_RX 10u
#define DMAREQ_SPI1_TX 11u

/* USB identity: the pid.codes test ID, for development only -- a device that is passed on needs an ID of its own
 * (firmware/stm32/README.md "USB identity") */
#ifndef USB_VID
#define USB_VID 0x1209u
#endif
#ifndef USB_PID
#define USB_PID 0x0001u
#endif
#define USB_BCD_DEVICE 0x0100u /* firmware 1.0 */
#define USB_MANUFACTURER "GLONASS L1 receiver project"
#define USB_PRODUCT "GLONASS L1 receiver"

#endif
