/* SPI1 slave + DMA: one 64-byte frame per NSS-low period (docs/MCU_LINK.md "Physical layer"). */
#ifndef STM32_SPI_LINK_H
#define STM32_SPI_LINK_H

#include <stdint.h>

#include "link.h"

extern link_t g_link;

void spi_link_start(void); /* only with SYSCLK >= 24 MHz: a 12 MHz SCK needs PCLK2 >= 2 x SCK (slave) */
void spi_link_stop(void);
int spi_link_running(void);
uint32_t spi_link_isr_last(void);
uint32_t spi_link_isr_max(void);
uint32_t spi_link_late(void);

#endif
