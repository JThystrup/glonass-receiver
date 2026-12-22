/* mock generated/csr.h -- the "pps" CSR bank of interface v1.1 as LiteX's csr.h names it (pps_<name>_read /
 * _write), backed by pps_mock.c, so tests/test_fw_pps.py can compile and drive firmware/gnss/hal_litex_pps.h
 * on the host before the gateware's own csr.h exists.  -DMOCK_NO_PPS: a SoC without the core. */
#ifndef MOCK_GENERATED_CSR_H
#define MOCK_GENERATED_CSR_H

#include <stdint.h>

#ifndef MOCK_NO_PPS
#define CSR_PPS_BASE 0xF0008000L

enum { MOCK_TARGET_LO, MOCK_TARGET_HI, MOCK_WIDTH, MOCK_PERIOD, MOCK_CTRL, MOCK_ARM, MOCK_STATUS, MOCK_LAST_LO,
       MOCK_LAST_HI, MOCK_NREG };
void mock_write(int reg, uint32_t v);
uint32_t mock_read(int reg);

static inline void pps_target_lo_write(uint32_t v) { mock_write(MOCK_TARGET_LO, v); }
static inline void pps_target_hi_write(uint32_t v) { mock_write(MOCK_TARGET_HI, v); }
static inline void pps_width_write(uint32_t v) { mock_write(MOCK_WIDTH, v); }
static inline void pps_period_write(uint32_t v) { mock_write(MOCK_PERIOD, v); }
static inline void pps_ctrl_write(uint32_t v) { mock_write(MOCK_CTRL, v); }
static inline void pps_arm_write(uint32_t v) { mock_write(MOCK_ARM, v); }
static inline uint32_t pps_status_read(void) { return mock_read(MOCK_STATUS); }
static inline uint32_t pps_last_lo_read(void) { return mock_read(MOCK_LAST_LO); }
static inline uint32_t pps_last_hi_read(void) { return mock_read(MOCK_LAST_HI); }
#endif

#endif
