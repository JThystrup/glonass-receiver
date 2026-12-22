/* epd.c -- see epd.h.  UC8151D command set; the init values follow the flexible 2.9" UC8151D panels' usual
 * full-refresh set (KW mode, LUT from OTP, 128 x 296).
 * BMS=1: the SSD1680 driver of the GDEY027T91 (the second half of the file) on the same transport (pins, USART2,
 * the byte and command functions); every register value there is from the data sheets named in epd.h. */
#include "epd.h"

#include "clock.h"
#include "stm32g4xx.h"

/* pins */
#define CS_PORT GPIOA
#define CS_PIN 0u
#define DC_PORT GPIOA
#define DC_PIN 1u
#define MOSI_PIN 2u  /* GPIOA, USART2_TX AF7 */
#define SCK_PIN 5u   /* GPIOB, USART2_CK AF7 */
#define RST_PORT GPIOB
#define RST_PIN 7u
#define BUSY_PORT GPIOB
#define BUSY_PIN 10u
#ifndef BMS_BOARD
#define ENA_PORT GPIOA
#define ENA_PIN 3u   /* the breakout's regulator enable: low = the breakout is unpowered */
#endif
#define AF_USART2 7u

#ifndef EPD_SCK_HZ
#define EPD_SCK_HZ 4000000u /* UC8151D write cycle >= 100 ns; 4 MHz leaves room for flying leads */
#endif
#ifndef EPD_BITBANG
#define EPD_BITBANG 0       /* 1: GPIO SPI instead of USART2 (make EPD_BITBANG=1) */
#endif
#define EPD_CHUNK 512u      /* bytes per epd_poll call: ~1.3 ms at 4 MHz (10 bit times a byte) */

#ifndef BMS_BOARD
/* UC8151D commands */
#define C_PSR 0x00u
#define C_PWR 0x01u
#define C_POF 0x02u
#define C_PON 0x04u
#define C_BTST 0x06u
#define C_DSLP 0x07u
#define C_DTM1 0x10u
#define C_DSP 0x11u
#define C_DRF 0x12u
#define C_DTM2 0x13u
#define C_PLL 0x30u
#define C_CDI 0x50u
#define C_TRES 0x61u
#define C_VDCS 0x82u

/* timeouts (ms) */
#define T_RESET 10u
#define T_READY 500u
#define T_PON 1000u
#define T_REFRESH 15000u
#define T_POF 1000u
#define T_BUSY_LOW 100u /* a refresh holds BUSY low for seconds: not low within this long, it never started */

enum { S_IDLE = 0, S_RST_LO, S_RST_HI, S_WAIT_READY, S_PON, S_OLD, S_NEW, S_REFRESH, S_POF };
#else
/* SSD1680 commands (GDEY027T91 data sheet section 7 = the SSD1680 command table) */
#define C_DRIVER_OUT 0x01u /* driver output control: gate lines (MUX), gate scan order */
#define C_DSLP 0x10u       /* deep sleep mode */
#define C_ENTRY 0x11u      /* data entry mode: address counter direction */
#define C_SWRESET 0x12u    /* SW reset: commands and parameters to their defaults (not the RAM) */
#define C_TSENSOR 0x18u    /* temperature sensor selection */
#define C_MASTER 0x20u     /* master activation: runs the sequence chosen with 0x22 */
#define C_UPDATE2 0x22u    /* display update control 2: the sequence */
#define C_WRAM_BW 0x24u    /* write the B/W RAM: 1 = white, 0 = black */
#define C_BORDER 0x3Cu     /* border waveform control (VBD) */
#define C_RAMX 0x44u       /* RAM X window (bytes of 8 sources) */
#define C_RAMY 0x45u       /* RAM Y window (gate lines) */
#define C_XCOUNT 0x4Eu     /* RAM X address counter */
#define C_YCOUNT 0x4Fu     /* RAM Y address counter */

/* timeouts (ms); the data sheets give no reset pulse width: 10 ms each way, as for the UC8151D */
#define T_RESET 10u
#define T_READY 500u       /* BUSY low after the hardware reset */
#define T_SWRESET 10u      /* "SW Reset by Command 0x12, Wait 10ms" (both data sheets' operating sequence) */
#define T_SWRESET_MAX 500u
#define T_LUT 1000u        /* the temperature and OTP waveform load */
#define T_REFRESH 15000u   /* the full update: 3 s typical at 25 C (GDEY027T91 section 6), longer in the cold */
#define T_BUSY_HIGH 100u   /* the update holds BUSY high for seconds: not high within this long, it never started */

enum { S_IDLE = 0, S_RST_LO, S_RST_HI, S_WAIT_READY, S_SWRESET, S_LUT, S_NEW, S_REFRESH };
#endif

static struct {
    uint8_t state, result, busy_seen;
    uint32_t t0, pos;
    const uint8_t *old_fb, *new_fb;
    epd_status_t st;
} e;

static inline void pin_set(GPIO_TypeDef *p, uint32_t pin, int v)
{
    p->BSRR = v ? (1u << pin) : (1u << (pin + 16u));
}

static inline int panel_ready(void)
{
#ifdef BMS_BOARD
    return !((BUSY_PORT->IDR >> BUSY_PIN) & 1u); /* SSD1680 BUSY low = idle */
#else
    return (BUSY_PORT->IDR >> BUSY_PIN) & 1u; /* BUSY_N high = idle */
#endif
}

static void gpio_mode(GPIO_TypeDef *p, uint32_t pin, uint32_t mode, uint32_t pull)
{
    p->PUPDR = (p->PUPDR & ~(3u << (pin * 2u))) | (pull << (pin * 2u));
    p->OSPEEDR = (p->OSPEEDR & ~(3u << (pin * 2u))) | (1u << (pin * 2u)); /* medium */
    p->OTYPER &= ~(1u << pin);
    p->MODER = (p->MODER & ~(3u << (pin * 2u))) | (mode << (pin * 2u));
}

static __attribute__((unused)) void gpio_af(GPIO_TypeDef *p, uint32_t pin, uint32_t af)
{
    p->AFR[pin >> 3] = (p->AFR[pin >> 3] & ~(15u << ((pin & 7u) * 4u))) | (af << ((pin & 7u) * 4u));
    gpio_mode(p, pin, 2u, 0u);
}

/* USART2's kernel clock: PCLK1 (RCC_CCIPR USART2SEL stays at its reset value 00) */
static uint32_t pclk1_hz(void)
{
    static const uint8_t ahb_shift[8] = {1, 2, 3, 4, 6, 7, 8, 9}; /* HPRE 1000..1111: /2 .. /512 */
    uint32_t cfgr = RCC->CFGR, hz = clock_sysclk_hz();
    uint32_t hpre = (cfgr & RCC_CFGR_HPRE_Msk) >> RCC_CFGR_HPRE_Pos;
    uint32_t ppre = (cfgr & RCC_CFGR_PPRE1_Msk) >> RCC_CFGR_PPRE1_Pos;
    if (hpre & 8u)
        hz >>= ahb_shift[hpre & 7u];
    if (ppre & 4u)
        hz >>= (ppre & 3u) + 1u;
    return hz;
}

/* USART2: synchronous master, 8 bits, MSB first, CPOL 0 / CPHA 0 (SPI mode 0), clock on the last bit too */
static void usart_config(void)
{
    uint32_t brr = (pclk1_hz() + EPD_SCK_HZ - 1u) / EPD_SCK_HZ;
    if (brr < 16u)
        brr = 16u;
    USART2->CR1 = 0; /* UE 0: BRR and the clock bits may be written */
    USART2->CR2 = USART_CR2_CLKEN | USART_CR2_LBCL | USART_CR2_MSBFIRST;
    USART2->CR3 = 0;
    USART2->PRESC = 0;
    USART2->BRR = brr;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
    e.st.brr = brr;
}

#if EPD_BITBANG
/* GPIO SPI on the same pins (a check of the USART path): mode 0, MSB first, ~0.7 MHz at 144 MHz, ~70 kHz on HSI16 */
#define BB_DELAY 20
static inline void bb_wait(void)
{
    for (volatile int i = 0; i < BB_DELAY; i++) {
    }
}

static int tx_byte(uint8_t b)
{
    int i;
    for (i = 7; i >= 0; i--) {
        pin_set(GPIOA, MOSI_PIN, (b >> i) & 1);
        bb_wait();
        pin_set(GPIOB, SCK_PIN, 1);
        bb_wait();
        pin_set(GPIOB, SCK_PIN, 0);
    }
    return 0;
}

static int tx_done(void)
{
    bb_wait();
    return 0;
}
#else
/* polled bytes; bounded so a stopped USART ends in a fault, not in the watchdog */
static int tx_byte(uint8_t b)
{
    uint32_t n = 200000u;
    while (!(USART2->ISR & USART_ISR_TXE_TXFNF))
        if (--n == 0u)
            return -1;
    USART2->TDR = b;
    return 0;
}

static int tx_done(void)
{
    uint32_t n = 200000u;
    while (!(USART2->ISR & USART_ISR_TC))
        if (--n == 0u)
            return -1;
    return 0;
}
#endif

/* how long BUSY takes to follow RST (us, 0xFFFF: not within the limit): a panel takes some time after the reset is
 * released; 0 us both ways means the BUSY input sits on the reset net itself (a wiring check) */
static uint32_t busy_follow_us(int want_ready, uint32_t limit_us)
{
    uint32_t mhz = clock_sysclk_hz() / 1000000u, t0 = clock_cycles();
    if (mhz == 0u)
        mhz = 16u;
    for (;;) {
        uint32_t us = (clock_cycles() - t0) / mhz;
        if (panel_ready() == want_ready)
            return us;
        if (us > limit_us)
            return 0xFFFFu;
    }
}

static int bulk_begin(uint8_t c)
{
    pin_set(DC_PORT, DC_PIN, 0);
    pin_set(CS_PORT, CS_PIN, 0);
    if (tx_byte(c) || tx_done())
        return -1;
    pin_set(DC_PORT, DC_PIN, 1);
    return 0;
}

static int bulk_end(void)
{
    int r = tx_done();
    pin_set(CS_PORT, CS_PIN, 1);
    return r;
}

static int cmd(uint8_t c, const uint8_t *d, uint32_t n)
{
    uint32_t i;
    if (bulk_begin(c))
        return -1;
    for (i = 0; i < n; i++)
        if (tx_byte(d[i]))
            return -1;
    return bulk_end();
}

static void fault(uint32_t code)
{
    pin_set(CS_PORT, CS_PIN, 1);
    pin_set(DC_PORT, DC_PIN, 1);
    e.st.faults++;
    e.st.last_fault = code;
    e.result = EPD_RES_FAIL;
    e.state = S_IDLE;
}

#ifndef BMS_BOARD
static int panel_init(void)
{
    static const uint8_t pwr[] = {0x03, 0x00, 0x2B, 0x2B, 0x03}; /* internal VDS/VDG, VGH/VGL 16 V, VDH/VDL 11 V */
    static const uint8_t btst[] = {0x17, 0x17, 0x17};             /* booster soft start A, B, C */
    static const uint8_t psr[] = {0x1F};    /* LUT from OTP, KW (black / white) mode, scan up, shift right, booster on */
    static const uint8_t pll[] = {0x3A};    /* 100 Hz frame rate */
    static const uint8_t tres[] = {EPD_SRC, EPD_GATES >> 8, EPD_GATES & 0xFFu};
    static const uint8_t vdcs[] = {0x12};   /* VCOM DC -1.0 V */
    static const uint8_t cdi[] = {0x97};    /* border white, data polarity: 1 = white */
    return cmd(C_PWR, pwr, sizeof pwr) || cmd(C_BTST, btst, sizeof btst) || cmd(C_PSR, psr, sizeof psr) ||
           cmd(C_PLL, pll, sizeof pll) || cmd(C_TRES, tres, sizeof tres) || cmd(C_VDCS, vdcs, sizeof vdcs) ||
           cmd(C_CDI, cdi, sizeof cdi) || cmd(C_PON, 0, 0);
}
#endif

/* the next chunk of a frame; 1 when the frame is out */
static int send_chunk(const uint8_t *fb)
{
    uint32_t end = e.pos + EPD_CHUNK;
    if (end > EPD_FB_BYTES)
        end = EPD_FB_BYTES;
    for (; e.pos < end; e.pos++)
        if (tx_byte(fb[e.pos]))
            return -1;
    return e.pos == EPD_FB_BYTES;
}

#ifndef BMS_BOARD
void epd_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    pin_set(ENA_PORT, ENA_PIN, 0);
    gpio_mode(ENA_PORT, ENA_PIN, 1u, 0u); /* keep the breakout off (its 10k pull-down did until now) */
    pin_set(CS_PORT, CS_PIN, 1);
    pin_set(DC_PORT, DC_PIN, 1);
    pin_set(RST_PORT, RST_PIN, 1);
    gpio_mode(CS_PORT, CS_PIN, 1u, 0u);
    gpio_mode(DC_PORT, DC_PIN, 1u, 0u);
    gpio_mode(RST_PORT, RST_PIN, 1u, 0u);
    gpio_mode(BUSY_PORT, BUSY_PIN, 0u, 2u); /* input, pull-down */
#if EPD_BITBANG
    pin_set(GPIOA, MOSI_PIN, 0);
    pin_set(GPIOB, SCK_PIN, 0);
    gpio_mode(GPIOA, MOSI_PIN, 1u, 0u);
    gpio_mode(GPIOB, SCK_PIN, 1u, 0u);
#else
    gpio_af(GPIOA, MOSI_PIN, AF_USART2);
    gpio_af(GPIOB, SCK_PIN, AF_USART2);
#endif
    usart_config();
    e.state = S_IDLE;
}

int epd_idle(void)
{
    return e.state == S_IDLE;
}

void epd_power(int on)
{
    pin_set(ENA_PORT, ENA_PIN, on);
    e.st.powered = (uint32_t)(on != 0);
}

int epd_start(const uint8_t *old_fb, const uint8_t *new_fb, uint32_t now_ms)
{
    if (e.state != S_IDLE)
        return 0;
    e.old_fb = old_fb;
    e.new_fb = new_fb;
    e.result = EPD_RES_NONE;
    usart_config(); /* the clock may have changed since (HSI16 -> PLL, or a CSS fall-back) */
    pin_set(RST_PORT, RST_PIN, 0);
    e.st.rst_busy_low_us = busy_follow_us(0, 1000u);
    e.t0 = now_ms;
    e.state = S_RST_LO;
    return 1;
}

void epd_poll(uint32_t now_ms)
{
    uint32_t dt = now_ms - e.t0;
    int r;
    switch (e.state) {
    case S_RST_LO:
        if (dt >= T_RESET) {
            pin_set(RST_PORT, RST_PIN, 1);
            e.st.rst_busy_high_us = busy_follow_us(1, 5000u);
            e.t0 = now_ms;
            e.state = S_RST_HI;
        }
        break;
    case S_RST_HI:
        if (dt >= T_RESET) {
            e.t0 = now_ms;
            e.state = S_WAIT_READY;
        }
        break;
    case S_WAIT_READY:
        if (panel_ready()) {
            if (panel_init()) {
                fault(EPD_F_USART);
                break;
            }
            e.t0 = now_ms;
            e.state = S_PON;
        } else if (dt > T_READY)
            fault(EPD_F_NO_PANEL);
        break;
    case S_PON:
        if (dt >= 2u && panel_ready()) {
            e.pos = 0;
            if (bulk_begin(C_DTM1)) {
                fault(EPD_F_USART);
                break;
            }
            e.state = S_OLD;
        } else if (dt > T_PON)
            fault(EPD_F_PON);
        break;
    case S_OLD:
        r = send_chunk(e.old_fb);
        if (r < 0 || (r == 1 && (bulk_end() || bulk_begin(C_DTM2)))) {
            fault(EPD_F_USART);
            break;
        }
        if (r == 1) {
            e.pos = 0;
            e.state = S_NEW;
        }
        break;
    case S_NEW:
        r = send_chunk(e.new_fb);
        if (r < 0 || (r == 1 && (bulk_end() || cmd(C_DSP, 0, 0) || cmd(C_DRF, 0, 0)))) {
            fault(EPD_F_USART);
            break;
        }
        if (r == 1) {
            e.t0 = now_ms;
            e.busy_seen = 0;
            e.state = S_REFRESH;
        }
        break;
    case S_REFRESH:
        if (!panel_ready()) {
            e.busy_seen = 1;
            if (dt > T_REFRESH)
                fault(EPD_F_REFRESH);
        } else if (!e.busy_seen) {
            if (dt > T_BUSY_LOW)
                fault(EPD_F_IGNORED);
        } else {
            e.st.refresh_ms = dt;
            if (cmd(C_POF, 0, 0)) {
                fault(EPD_F_USART);
                break;
            }
            e.t0 = now_ms;
            e.state = S_POF;
        }
        break;
    case S_POF:
        if (dt >= 2u && panel_ready()) {
            static const uint8_t check[] = {0xA5};
            if (cmd(C_DSLP, check, sizeof check)) { /* deep sleep: the next update wakes it with a reset */
                fault(EPD_F_USART);
                break;
            }
            e.st.refreshes++;
            e.result = EPD_RES_OK;
            e.state = S_IDLE;
        } else if (dt > T_POF)
            fault(EPD_F_POF);
        break;
    default:
        break;
    }
}
#else /* BMS_BOARD: SSD1680 (GDEY027T91) */

/* section 14 step 3 (after the SW reset) and step 4, from the command table:
 *   0x01  MUX = A[8:0] + 1 = 264 gate lines; B = 0 (POR): GD 0 = G0 first, SM 0 = left / right interlaced, TB 0 =
 *         scan G0 -> G263
 *   0x11  A = 0x03 (POR): X and Y increment, the address counter steps in X first
 *   0x44  X window bytes 0x00..0x15 = sources S0..S175 (the POR window, written anyway)
 *   0x45  Y window 0..263 (POR 0..0x127 = 296 lines)
 *   0x3C  A = 0x05: A[7:6] 00 = GS transition, A[2] 1 = follow the LUT, A[1:0] 01 = LUT1 = white (SSD1680 Table 6-5:
 *         R 0 / BW 1 = white): the border follows a white pixel (POR 0xC0 leaves VBD floating)
 *   0x18  A = 0x80: the internal temperature sensor (POR 0x48 = an external I2C sensor; the board leaves TSCL / TSDA
 *         open)
 *   0x22  A = 0xB1 then 0x20: clock on, load the temperature, load the OTP waveform for display mode 1, clock off
 * Not sent: 0x0C (soft start: the POR values 8B 9C 96 0F; the data sheets give no other values for this panel) and
 * 0x21 (display update control 1: POR = both RAMs normal, sources S0..S175, which is this panel). */
static int panel_init(void)
{
    static const uint8_t drv[] = {(EPD_GATES - 1u) & 0xFFu, (EPD_GATES - 1u) >> 8, 0x00};
    static const uint8_t entry[] = {0x03};
    static const uint8_t ramx[] = {0x00, EPD_SRC / 8u - 1u};
    static const uint8_t ramy[] = {0x00, 0x00, (EPD_GATES - 1u) & 0xFFu, (EPD_GATES - 1u) >> 8};
    static const uint8_t border[] = {0x05};
    static const uint8_t tsensor[] = {0x80};
    static const uint8_t lut[] = {0xB1};
    return cmd(C_DRIVER_OUT, drv, sizeof drv) || cmd(C_ENTRY, entry, sizeof entry) || cmd(C_RAMX, ramx, sizeof ramx) ||
           cmd(C_RAMY, ramy, sizeof ramy) || cmd(C_BORDER, border, sizeof border) ||
           cmd(C_TSENSOR, tsensor, sizeof tsensor) || cmd(C_UPDATE2, lut, sizeof lut) || cmd(C_MASTER, 0, 0);
}

void epd_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    /* no ENA: PA3 is the gauge's ALRT# on this board (src/battery.c makes it an input) */
    pin_set(CS_PORT, CS_PIN, 1);
    pin_set(DC_PORT, DC_PIN, 1);
    pin_set(RST_PORT, RST_PIN, 1);
    gpio_mode(CS_PORT, CS_PIN, 1u, 0u);
    gpio_mode(DC_PORT, DC_PIN, 1u, 0u);
    gpio_mode(RST_PORT, RST_PIN, 1u, 0u);
    gpio_mode(BUSY_PORT, BUSY_PIN, 0u, 1u); /* input, pull-up: no panel reads "busy" (SSD1680 BUSY is active high) */
#if EPD_BITBANG
    pin_set(GPIOA, MOSI_PIN, 0);
    pin_set(GPIOB, SCK_PIN, 0);
    gpio_mode(GPIOA, MOSI_PIN, 1u, 0u);
    gpio_mode(GPIOB, SCK_PIN, 1u, 0u);
#else
    gpio_af(GPIOA, MOSI_PIN, AF_USART2);
    gpio_af(GPIOB, SCK_PIN, AF_USART2);
#endif
    usart_config();
    e.state = S_IDLE;
}

int epd_idle(void)
{
    return e.state == S_IDLE;
}

/* old_fb is not used: the full update drives every pixel from the B/W RAM alone (epd.h) */
int epd_start(const uint8_t *old_fb, const uint8_t *new_fb, uint32_t now_ms)
{
    (void)old_fb;
    if (e.state != S_IDLE)
        return 0;
    e.new_fb = new_fb;
    e.result = EPD_RES_NONE;
    usart_config(); /* the clock may have changed since (HSI16 -> PLL, or a CSS fall-back) */
    pin_set(RST_PORT, RST_PIN, 0); /* also the way out of deep sleep (0x10: "To Exit Deep Sleep mode ... HWRESET") */
    e.st.rst_busy_low_us = busy_follow_us(0, 1000u); /* here: BUSY high (busy) after RES# low */
    e.t0 = now_ms;
    e.state = S_RST_LO;
    return 1;
}

void epd_poll(uint32_t now_ms)
{
    static const uint8_t display[] = {0xC7}; /* clock on, analog on, display mode 1, analog off, oscillator off */
    static const uint8_t sleep1[] = {0x01};  /* deep sleep mode 1 */
    static const uint8_t zero[] = {0x00, 0x00};
    uint32_t dt = now_ms - e.t0;
    int r;
    switch (e.state) {
    case S_RST_LO:
        if (dt >= T_RESET) {
            pin_set(RST_PORT, RST_PIN, 1);
            e.st.rst_busy_high_us = busy_follow_us(1, 5000u); /* here: BUSY low (idle) after RES# high */
            e.t0 = now_ms;
            e.state = S_RST_HI;
        }
        break;
    case S_RST_HI:
        if (dt >= T_RESET) {
            e.t0 = now_ms;
            e.state = S_WAIT_READY;
        }
        break;
    case S_WAIT_READY: /* no command while BUSY is high (GDEY027T91 note 5-4) */
        if (panel_ready()) {
            if (cmd(C_SWRESET, 0, 0)) {
                fault(EPD_F_USART);
                break;
            }
            e.t0 = now_ms;
            e.state = S_SWRESET;
        } else if (dt > T_READY)
            fault(EPD_F_NO_PANEL);
        break;
    case S_SWRESET:
        if (dt >= T_SWRESET && panel_ready()) {
            if (panel_init()) {
                fault(EPD_F_USART);
                break;
            }
            e.t0 = now_ms;
            e.state = S_LUT;
        } else if (dt > T_SWRESET_MAX)
            fault(EPD_F_SWRESET);
        break;
    case S_LUT: /* section 14 step 5: the frame from RAM address (0, 0) */
        if (dt >= 2u && panel_ready()) {
            e.pos = 0;
            if (cmd(C_XCOUNT, zero, 1u) || cmd(C_YCOUNT, zero, 2u) || bulk_begin(C_WRAM_BW)) {
                fault(EPD_F_USART);
                break;
            }
            e.state = S_NEW;
        } else if (dt > T_LUT)
            fault(EPD_F_LUT);
        break;
    case S_NEW:
        r = send_chunk(e.new_fb);
        if (r < 0 || (r == 1 && (bulk_end() || cmd(C_UPDATE2, display, sizeof display) || cmd(C_MASTER, 0, 0)))) {
            fault(EPD_F_USART);
            break;
        }
        if (r == 1) {
            e.t0 = now_ms;
            e.busy_seen = 0;
            e.state = S_REFRESH;
        }
        break;
    case S_REFRESH:
        if (!panel_ready()) {
            e.busy_seen = 1;
            if (dt > T_REFRESH)
                fault(EPD_F_REFRESH);
        } else if (!e.busy_seen) {
            if (dt > T_BUSY_HIGH)
                fault(EPD_F_IGNORED);
        } else {
            e.st.refresh_ms = dt;
            /* deep sleep 1 (BUSY then stays high); the waveform has ended, so no power-off step of its own: 0xC7
             * switched the analog part and the oscillator off */
            if (cmd(C_DSLP, sleep1, sizeof sleep1)) {
                fault(EPD_F_USART);
                break;
            }
            e.st.refreshes++;
            e.result = EPD_RES_OK;
            e.state = S_IDLE;
        }
        break;
    default:
        break;
    }
}
#endif

int epd_take_result(void)
{
    int r = e.result;
    e.result = EPD_RES_NONE;
    return r;
}

const epd_status_t *epd_status(void)
{
    return &e.st;
}
