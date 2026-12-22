/* Selects the generated table set for ACQ_LOG2N and checks it matches. */
#ifndef ACQ_TABLES_H
#define ACQ_TABLES_H
#include "acq.h"
#if ACQ_LOG2N == 10
#include "acq_tables_1024.h"
#elif ACQ_LOG2N == 11
#include "acq_tables_2048.h"
#else
#error "no generated tables for this ACQ_LOG2N (run glonass.acquire_fw_model.write_c_tables)"
#endif
ACQ_STATIC_ASSERT(ACQ_TAB_LOG2N == ACQ_LOG2N, tables_match_n);
#endif
