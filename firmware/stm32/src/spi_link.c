/* SPI1 slave with DMA for the FPGA <-> STM32 link (docs/MCU_LINK.md; the frame logic is src/link.c).
 *
 * The FPGA (master) clocks one 64-byte frame per NSS-low period at 12 MHz, mode 0, and keeps NSS high for at
 * least 20 us between frames.  DMA1 channel 1 (DMAMUX request SPI1_RX) writes the 64 MOSI bytes to rx_frame,
 * DMA1 channel 2 (SPI1_TX) feeds the 64 MISO bytes from tx_frame.  The NSS rising edge (PA4 is the hardware NSS
 * input and EXTI line 4 at once) ends a frame; its interrupt, the highest priority in the system and running
 * from CCM SRAM, then
 *   1. waits (bounded) for the last received byte's DMA transfer,
 *   2. stops both DMA channels and resets SPI1 through RCC (empties both FIFOs: a short or misaligned frame can
 *      never leave a stale byte that would shift the next one),
 *   3. hands the 64 MOSI bytes to link_take_frame() (or counts a short frame),
 *   4. builds the next MISO frame with link_build_frame() -- AFTER taking the FPGA's frame, so its payload obeys
 *      the RXRDY the FPGA has just sent, as the 118-byte rule assumes --
 *   5. re-arms SPI1 and both DMA channels (RM0440 order: RXDMAEN, DMA channels, TXDMAEN, SPE).
 * All of it has to fit in the 20 us NSS gap; the status block records the longest run (isr_max_cyc) and frames
 * that started before the re-arm finished (late_rearm). */
#include "spi_link.h"

#include "board.h"
#include "stm32g4xx.h"

#define RAMFUNC __attribute__((section(".ramfunc")))

link_t g_link;
static uint8_t rx_frame[LINK_FRAME_LEN] __attribute__((aligned(4)));
static uint8_t tx_frame[LINK_FRAME_LEN] __attribute__((aligned(4)));
static volatile int running;
static volatile uint32_t isr_last, isr_max, late;

#define DMA_RX DMA1_Channel1 /* DMAMUX1 channel 0 */
#define DMA_TX DMA1_Channel2 /* DMAMUX1 channel 1 */
#define NSS_HIGH() ((GPIOA->IDR & (1u << PIN_SPI_NSS)) != 0u)

static void pin_mode(GPIO_TypeDef *g, uint32_t pin, uint32_t mode, uint32_t af, uint32_t speed)
{
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << ((pin & 7u) * 4u))) | (af << ((pin & 7u) * 4u));
    g->OSPEEDR = (g->OSPEEDR & ~(3u << (pin * 2u))) | (speed << (pin * 2u));
    g->PUPDR &= ~(3u << (pin * 2u));
    g->MODER = (g->MODER & ~(3u << (pin * 2u))) | (mode << (pin * 2u));
}

RAMFUNC static void arm(void)
{
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    SPI1->CR1 = 0; /* slave, CPOL 0, CPHA 0, MSB first, hardware NSS (SSM 0), full duplex */
    SPI1->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH | SPI_CR2_RXDMAEN; /* 8-bit, RXNE at 1 byte */
    DMA_RX->CPAR = (uint32_t)&SPI1->DR;
    DMA_RX->CMAR = (uint32_t)rx_frame;
    DMA_RX->CNDTR = LINK_FRAME_LEN;
    DMA_RX->CCR = DMA_CCR_MINC | DMA_CCR_PL_1 | DMA_CCR_PL_0 | DMA_CCR_EN; /* periph -> mem, bytes, very high */
    DMA_TX->CPAR = (uint32_t)&SPI1->DR;
    DMA_TX->CMAR = (uint32_t)tx_frame;
    DMA_TX->CNDTR = LINK_FRAME_LEN;
    DMA_TX->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_PL_1 | DMA_CCR_EN; /* mem -> periph, bytes, high */
    SPI1->CR2 |= SPI_CR2_TXDMAEN; /* the DMA preloads the TX FIFO: MISO is ready before NSS falls */
    SPI1->CR1 |= SPI_CR1_SPE;
}

RAMFUNC static void spi_reset(void)
{
    DMA_RX->CCR = 0;
    DMA_TX->CCR = 0;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
}

/* the end of a frame: NSS rising edge */
RAMFUNC void EXTI4_IRQHandler(void)
{
    uint32_t start = TIM2->CNT;
    EXTI->PR1 = EXTI_PR1_PIF4;
    uint32_t left = DMA_RX->CNDTR;
    for (uint32_t i = 0; left != 0u && i < 64u; i++) /* the last byte's DMA write, if still on its way */
        left = DMA_RX->CNDTR;
    spi_reset();
    if (left == 0u)
        (void)link_take_frame(&g_link, rx_frame);
    else
        link_short_frame(&g_link); /* NSS rose before 64 bytes (or the link started mid-frame) */
    link_build_frame(&g_link, tx_frame);
    arm();
    if (!NSS_HIGH())
        late++; /* the FPGA started the next frame before the re-arm: that frame is lost */
    uint32_t d = TIM2->CNT - start;
    isr_last = d;
    if (d > isr_max)
        isr_max = d;
}

void spi_link_start(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    spi_reset();
    DMAMUX1_Channel0->CCR = DMAREQ_SPI1_RX;
    DMAMUX1_Channel1->CCR = DMAREQ_SPI1_TX;

    /* PA4 NSS, PA5 SCK, PA7 MOSI inputs; PA6 MISO output, medium slew (12 Mb/s through R54 33R; slower edges
     * than "high" for the RF next door) */
    pin_mode(GPIOA, PIN_SPI_NSS, 2u, AF_SPI1, 0u);
    pin_mode(GPIOA, PIN_SPI_SCK, 2u, AF_SPI1, 0u);
    pin_mode(GPIOA, PIN_SPI_MOSI, 2u, AF_SPI1, 0u);
    pin_mode(GPIOA, PIN_SPI_MISO, 2u, AF_SPI1, 1u);

    /* EXTI4 <- PA4, rising edge only */
    SYSCFG->EXTICR[1] &= ~SYSCFG_EXTICR2_EXTI4; /* port A */
    EXTI->FTSR1 &= ~EXTI_FTSR1_FT4;
    EXTI->RTSR1 |= EXTI_RTSR1_RT4;
    EXTI->PR1 = EXTI_PR1_PIF4;
    EXTI->IMR1 |= EXTI_IMR1_IM4;

    link_restart(&g_link); /* a new FPGA configuration: no peer RXRDY yet, no last sequence number */
    link_build_frame(&g_link, tx_frame);
    arm(); /* if NSS is low right now, this first frame comes out short and is dropped at its rising edge */
    NVIC_SetPriority(EXTI4_IRQn, 0);
    NVIC_ClearPendingIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI4_IRQn);
    running = 1;
}

void spi_link_stop(void)
{
    NVIC_DisableIRQ(EXTI4_IRQn);
    EXTI->IMR1 &= ~EXTI_IMR1_IM4;
    spi_reset();
    /* MISO undriven while the link is off (analog = reset state); the FPGA's pull-up reads 0xFF */
    pin_mode(GPIOA, PIN_SPI_MISO, 3u, 0u, 0u);
    running = 0;
}

int spi_link_running(void)
{
    return running;
}

uint32_t spi_link_isr_last(void)
{
    return isr_last;
}

uint32_t spi_link_isr_max(void)
{
    return isr_max;
}

uint32_t spi_link_late(void)
{
    return late;
}
