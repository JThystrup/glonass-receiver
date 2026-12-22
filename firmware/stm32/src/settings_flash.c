/* settings_flash.c -- the settings area (src/settings.h) in the STM32's flash: pages 126 and 127 of bank 2.
 *
 * Dual-bank mode (option bit DBANK, set on the parts as they come): 2 KB pages, and bank 2 can be erased and
 * programmed while the program runs from bank 1.  The linker script ends the program's flash 4 KB short of the top.
 * RM0440 3.3.7 / 3.3.8: unlock with the two keys, erase a page with PER + BKER + PNB + STRT, program a double word
 * with PG (the two words written in order), lock again.  A double word cut off while it was programmed can fail the
 * ECC: its read raises an NMI with FLASH_ECCR.ECCD -- sf_read reads with `probing` set, and the NMI handler
 * (src/clock.c) asks sf_nmi first, so that read fails instead of the MCU resetting (and resetting again at every start
 * as it reads the area). */
#include "settings.h"

#include "stm32g4xx.h"

#define SF_BASE 0x0807F000u /* bank 2, page 126 */
#define SF_PNB0 126u
#define SF_KEY1 0x45670123u
#define SF_KEY2 0xCDEF89ABu
#define SR_ERRORS (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR | \
                   FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR | FLASH_SR_OPTVERR)

#define SF_SCAN_MAGIC 0x5E77AB1Eu

static volatile uint8_t probing, ecc_hit;
static uint8_t erasing;
/* set while settings_load reads the area, in RAM a reset keeps: if a start resets in there (an ECC error the NMI did
 * not catch, say), the next start erases the area instead of reading it again -- the settings are lost, but the MCU
 * does not reset at every start */
__attribute__((section(".noinit"))) static volatile uint32_t sf_scan;

static void erase_now(uint32_t page);

int sf_usable(void)
{
    if (!(FLASH->OPTR & FLASH_OPTR_DBANK))
        return 0; /* (single bank: 4 KB pages, and no read-while-write) */
    if (sf_scan == SF_SCAN_MAGIC) {
        erase_now(0);
        erase_now(1);
    }
    sf_scan = SF_SCAN_MAGIC;
    return 1;
}

void sf_scan_done(void)
{
    sf_scan = 0;
}

/* the NMI (src/clock.c): 1 if it was an ECC double error of sf_read's read (cleared: that read fails) */
int sf_nmi(void)
{
    if (!probing || !(FLASH->ECCR & FLASH_ECCR_ECCD))
        return 0;
    FLASH->ECCR = FLASH_ECCR_ECCD; /* (rc_w1; ECCCIE stays 0) */
    ecc_hit = 1;
    return 1;
}

int sf_read(uint32_t off, uint32_t *w)
{
    ecc_hit = 0;
    probing = 1;
    __DSB();
    *w = *(volatile const uint32_t *)(SF_BASE + off);
    __DSB();
    __ISB();
    probing = 0;
    return ecc_hit ? -1 : 0;
}

static void unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK) {
        FLASH->KEYR = SF_KEY1;
        FLASH->KEYR = SF_KEY2;
    }
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP; /* (rc_w1: a stale error flag blocks the next operation) */
}

/* the data cache may hold words of the area as they read before an erase or a write (RM0440 3.3.4: reset it with
 * the cache off) */
static void dcache_flush(void)
{
    uint32_t acr = FLASH->ACR;
    if (!(acr & FLASH_ACR_DCEN))
        return;
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR = acr;
}

void sf_erase_start(uint32_t page)
{
    while (FLASH->SR & FLASH_SR_BSY) {
    }
    unlock();
    FLASH->CR = (FLASH->CR & ~(FLASH_CR_PNB_Msk | FLASH_CR_PG)) | FLASH_CR_PER | FLASH_CR_BKER |
                ((SF_PNB0 + (page & 1u)) << FLASH_CR_PNB_Pos);
    FLASH->CR |= FLASH_CR_STRT; /* ~22 ms (datasheet t_ERASE); the main loop goes on meanwhile */
    erasing = 1;
}

int sf_busy(void)
{
    if (!erasing)
        return 0;
    if (FLASH->SR & FLASH_SR_BSY)
        return 1;
    FLASH->CR &= ~(FLASH_CR_PER | FLASH_CR_BKER | FLASH_CR_PNB_Msk);
    FLASH->CR |= FLASH_CR_LOCK;
    dcache_flush();
    erasing = 0;
    return 0;
}

/* at the start only (before the watchdog runs): ~22 ms */
static void erase_now(uint32_t page)
{
    sf_erase_start(page);
    while (sf_busy()) {
    }
}

int sf_program(uint32_t off, const uint32_t w[2])
{
    volatile uint32_t *a = (volatile uint32_t *)(SF_BASE + off);
    uint32_t sr;
    while (FLASH->SR & FLASH_SR_BSY) {
    }
    unlock();
    FLASH->CR |= FLASH_CR_PG;
    a[0] = w[0];
    a[1] = w[1];
    while (FLASH->SR & FLASH_SR_BSY) { /* ~85 us (t_PROG) */
    }
    sr = FLASH->SR;
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP;
    FLASH->CR &= ~FLASH_CR_PG;
    FLASH->CR |= FLASH_CR_LOCK;
    dcache_flush();
    return (sr & SR_ERRORS) ? -1 : 0;
}
