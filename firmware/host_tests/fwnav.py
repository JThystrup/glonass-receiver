"""ctypes bindings for the host build of firmware/lib/nav (see build_nav_dll.py).

Structures mirror the C headers field for field; ``check_layout()`` asserts every mirrored
struct has the size the compiler produced, so a drift between the two is caught immediately.
"""
from __future__ import annotations

import ctypes as C
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_nav_dll  # noqa: E402

GLO_MAX_SLOT = 32
GLO_N_CHANNELS = 14
GLO_STRING_BITS = 85
GLO_DATA_SYMBOLS = 170
GLO_STRING_SYMBOLS = 200
GLO_TIME_MARK_LEN = 30
NAV_MAX_FIELDS = 8
NAV_ASM_BUF = 256
PVT_MAX_SATS = 16
NMEA_MAX_USED = 12
NMEA_MAX_VIEW = 16
GLO_DAY_UNKNOWN = -1
GLO_FREQ_UNKNOWN = 99

# navmsg kinds / Hamming statuses
NAV_KIND = dict(NONE=0, S1=1, S2=2, S3=3, S4=4, S5=5, ALM_A=6, ALM_B=7, F5S14=8, F5S15=9)
NAV_HAM = dict(OK=0, CHECK_BIT=1, CORRECTED=2, ERASED=3)
PVT_STATUS = dict(OK=0, TOO_FEW_SATELLITES=1, SINGULAR_GEOMETRY=2, NO_CONVERGENCE=3, EPHEMERIS_AGE=4,
                  RESIDUALS=5, IMPLAUSIBLE_SOLUTION=6, BAD_INPUT=7)
PVT_WEIGHT = dict(elevation=0, elevation_cn0=1, equal=2)
PVT_ELL = dict(wgs84=0, pz90=1)
PVT_EXCL = dict(NONE=0, NO_EPHEMERIS=1, UNHEALTHY=2, BELOW_MASK=3)

u8, i8, u16, i16, u32, i32, dbl = (C.c_uint8, C.c_int8, C.c_uint16, C.c_int16, C.c_uint32, C.c_int32, C.c_double)


class NavWord(C.Structure):
    _fields_ = [("w", u32 * 3)]

    @classmethod
    def from_int(cls, word: int) -> "NavWord":
        return cls((u32 * 3)(word & 0xFFFFFFFF, (word >> 32) & 0xFFFFFFFF, (word >> 64) & 0xFFFFFFFF))

    def to_int(self) -> int:
        return self.w[0] | (self.w[1] << 32) | (self.w[2] << 64)


class NavString(C.Structure):
    _fields_ = [("m", u8), ("kind", u8), ("nfields", u8), ("hamming", u8), ("polarity", u8), ("frame", u8),
                ("corrected_bit", u8), ("valid", u8), ("tk_s", u32), ("f", i32 * NAV_MAX_FIELDS), ("word", NavWord)]

    def fields(self) -> list[int]:
        return [int(self.f[i]) for i in range(self.nfields)]


class NavAsm(C.Structure):
    _fields_ = [("buf", i8 * NAV_ASM_BUF), ("size", u16), ("base", u32), ("lock", u32), ("locked", u8),
                ("confirmed", u8), ("misses", u8), ("thr_num", u8), ("thr_den", u8), ("max_misses", u8),
                ("n_pushed", u32), ("n_strings", u32), ("n_false_locks", u32)]


class NavAlmRaw(C.Structure):
    _fields_ = [("valid", u8), ("slot", u8), ("cn", u8), ("mn", u8), ("hn", u8), ("tau_a", i32), ("lambda_a", i32),
                ("delta_i", i32), ("omega", i32), ("delta_t", i32), ("delta_t_dot", i32), ("eps", u32),
                ("t_lambda", u32), ("na", u16)]


class NavAlmanac(C.Structure):
    _fields_ = [("slot", NavAlmRaw * (GLO_MAX_SLOT + 1))]


class NavEphRaw(C.Structure):
    _fields_ = [("valid", u8), ("has_s5", u8), ("slot", u8), ("health", u8), ("ln", u8), ("age_days", u8), ("p", u8),
                ("p1", u8), ("p2", u8), ("p3", u8), ("p4", u8), ("ft", u8), ("m_type", u8), ("n4", u8), ("tb_raw", u8),
                ("nt", u16), ("na", u16), ("tk_s", u32), ("x", i32), ("y", i32), ("z", i32), ("vx", i32), ("vy", i32),
                ("vz", i32), ("ax", i8), ("ay", i8), ("az", i8), ("tau_n", i32), ("gamma_n", i32), ("tau_c", i32),
                ("tau_gps", i32), ("delta_tau_n", i8)]


class NavDecoder(C.Structure):
    _fields_ = [("almanac", C.POINTER(NavAlmanac)), ("eph", NavEphRaw), ("cur", NavWord * 6), ("cur_mask", u8),
                ("frame", u8), ("last_m", u8), ("have_pending_alm", u8), ("pending_alm", NavString),
                ("have_time_params", u8), ("have_b", u8), ("na", u16), ("tau_c", i32), ("tau_gps", i32), ("n4", u8),
                ("b1", i32), ("b2", i32), ("kp", u8), ("tk_s", u32), ("n_erased", u32), ("n_eph", u32)]


class GloEph(C.Structure):
    _fields_ = [("valid", u8), ("slot", u8), ("health", u8), ("ln", u8), ("age_days", u8), ("p", u8), ("p1", u8),
                ("p2", u8), ("p3", u8), ("p4", u8), ("ft", u8), ("m_type", u8), ("has_freq", u8), ("freq_num", i8),
                ("has_tk", u8), ("has_tau_c", u8), ("n4", u8), ("nt", u16), ("day", i32), ("tb_s", dbl),
                ("pos", dbl * 3), ("vel", dbl * 3), ("acc", dbl * 3), ("tau_n", dbl), ("gamma_n", dbl),
                ("delta_tau_n", dbl), ("tk_s", dbl), ("tau_c", dbl), ("tau_gps", dbl)]


class GloProp(C.Structure):
    _fields_ = [("valid", u8), ("slot", u8), ("tb_s", dbl), ("t_s", dbl), ("s", dbl * 6)]


class PvtObs(C.Structure):
    _fields_ = [("slot", u8), ("has_k", u8), ("k", i8), ("has_pseudorange", u8), ("has_transmit_time", u8),
                ("has_cn0", u8), ("has_doppler", u8), ("pseudorange_m", dbl), ("transmit_time_s", dbl),
                ("cn0_dbhz", dbl), ("doppler_hz", dbl)]


class PvtConfig(C.Structure):
    _fields_ = [("elevation_mask_deg", dbl), ("troposphere", u8), ("weighting", u8), ("sigma_m", dbl),
                ("has_ifb", u8), ("ifb_m", dbl * GLO_N_CHANNELS), ("max_eph_age_s", dbl), ("use_unhealthy", u8),
                ("max_residual_m", dbl), ("max_pdop", dbl), ("height_min_m", dbl), ("height_max_m", dbl),
                ("has_x0", u8), ("x0", dbl * 3), ("max_iter", u8), ("coarse_tol_m", dbl), ("tol_m", dbl),
                ("step_s", dbl), ("ellipsoid", u8), ("skip_coarse", u8),
                ("reuse_last_eval", u8), ("has_height_aid", u8), ("height_aid_m", dbl),
                ("height_aid_sigma_m", dbl), ("raim_scale", dbl), ("sigma_rr_mps", dbl),
                ("raim_ambiguity_m", dbl), ("raim_ambiguity_mps", dbl), ("height_aid_vsigma_mps", dbl)]


class PvtSatInfo(C.Structure):
    _fields_ = [("slot", u8), ("has_k", u8), ("k", i8), ("used", u8), ("excluded", u8), ("elevation_deg", dbl),
                ("azimuth_deg", dbl), ("residual_m", dbl), ("sagnac_m", dbl), ("tropo_m", dbl), ("sat_clock_s", dbl),
                ("eph_age_s", dbl), ("transmit_time_s", dbl), ("sat_pos_m", dbl * 3), ("weight", dbl),
                ("has_range_rate_residual", u8), ("range_rate_residual_mps", dbl)]


class PvtSolution(C.Structure):
    _fields_ = [("status", u8), ("solution_valid", u8), ("ecef_m", dbl * 3), ("clock_bias_s", dbl), ("lat_deg", dbl),
                ("lon_deg", dbl), ("height_m", dbl), ("time_s", dbl), ("gdop", dbl), ("pdop", dbl), ("hdop", dbl),
                ("vdop", dbl), ("tdop", dbl), ("iterations", u8), ("n_used", u8), ("has_sigma0", u8),
                ("sigma0_m", dbl), ("has_velocity", u8), ("velocity_mps", dbl * 3), ("clock_drift", dbl),
                ("n_sats", u8), ("sats", PvtSatInfo * PVT_MAX_SATS), ("error_slot", u8), ("error_value", dbl),
                ("height_aided", u8)]


class PvtSnapshot(C.Structure):
    _fields_ = [("epoch_sample", u32), ("code_frac", u32), ("code_fcw", u32), ("ms_count", u32),
                ("string_start_s", u32), ("slot", u8), ("k", i8), ("has_doppler", u8), ("carr_fcw", i32),
                ("cn0_dbhz", dbl)]


class PvtTimeSplit(C.Structure):
    _fields_ = [("sec", u32), ("frac", dbl)]


class PvtRxClock(C.Structure):
    _fields_ = [("valid", u8), ("n0", u32), ("t0", PvtTimeSplit), ("fs_hz", dbl)]


class NmeaSat(C.Structure):
    _fields_ = [("slot", u8), ("el_deg", i8), ("az_deg", u16), ("cn0_dbhz", i8)]


class NmeaFix(C.Structure):
    _fields_ = [("valid", u8), ("quality", u8), ("fix_type", u8), ("has_time", u8), ("has_date", u8), ("utc_cs", u32),
                ("year", u16), ("month", u8), ("day", u8), ("lat_e7", i32), ("lon_e7", i32), ("alt_msl_cm", i32),
                ("geoid_sep_cm", i32), ("hdop_x100", u16), ("pdop_x100", u16), ("vdop_x100", u16),
                ("has_velocity", u8), ("speed_mmps", u32), ("course_mdeg", u32), ("n_used", u8),
                ("used_slots", u8 * NMEA_MAX_USED), ("n_view", u8), ("view", NmeaSat * NMEA_MAX_VIEW)]


class ReportSat(C.Structure):
    _fields_ = [("slot", u8), ("tracked", u8), ("cn0_dbhz", dbl)]


_LAYOUT = {
    "fw_sizeof_nav_word": NavWord, "fw_sizeof_nav_string": NavString, "fw_sizeof_nav_asm": NavAsm,
    "fw_sizeof_nav_decoder": NavDecoder, "fw_sizeof_nav_almanac": NavAlmanac, "fw_sizeof_nav_eph_raw": NavEphRaw,
    "fw_sizeof_nav_alm_raw": NavAlmRaw, "fw_sizeof_glo_eph": GloEph, "fw_sizeof_glo_prop": GloProp,
    "fw_sizeof_pvt_obs": PvtObs, "fw_sizeof_pvt_config": PvtConfig, "fw_sizeof_pvt_satinfo": PvtSatInfo,
    "fw_sizeof_pvt_solution": PvtSolution, "fw_sizeof_pvt_snapshot": PvtSnapshot,
    "fw_sizeof_pvt_rx_clock": PvtRxClock, "fw_sizeof_pvt_time_split": PvtTimeSplit, "fw_sizeof_nmea_fix": NmeaFix, "fw_sizeof_nmea_sat": NmeaSat,
    "fw_sizeof_report_sat": ReportSat,
}

_lib = None


def lib() -> C.CDLL:
    """The DLL with argtypes/restypes declared; built on first use."""
    global _lib
    if _lib is not None:
        return _lib
    L = build_nav_dll.load_dll()
    P = C.POINTER
    proto = {
        # navmsg
        "nav_get_bits": (u32, [P(NavWord), C.c_int, C.c_int]),
        "nav_set_bits": (None, [P(NavWord), C.c_int, C.c_int, u32]),
        "nav_sm_decode": (i32, [u32, C.c_int]),
        "nav_sm_encode": (u32, [i32, C.c_int]),
        "nav_hamming_check_bits": (u8, [P(NavWord)]),
        "nav_add_hamming": (None, [P(NavWord)]),
        "nav_hamming_decode": (C.c_int, [P(NavWord), P(C.c_int)]),
        "nav_relative_encode": (None, [P(NavWord), P(u8)]),
        "nav_relative_decode": (None, [P(u8), P(NavWord), P(C.c_int)]),
        "nav_symbols_to_tx_bits": (None, [P(i8), P(u8), P(i16)]),
        "nav_bits_to_symbols": (None, [P(u8), P(i8)]),
        "nav_string_kind": (C.c_int, [C.c_int, C.c_int]),
        "nav_h_to_channel": (C.c_int, [C.c_int]),
        "nav_channel_to_h": (C.c_int, [C.c_int]),
        "nav_unpack_string": (None, [P(NavWord), C.c_int, P(NavString)]),
        "nav_decode_word": (None, [P(NavWord), C.c_int, P(NavString)]),
        "nav_decode_tx_bits": (None, [P(u8), C.c_int, P(NavString)]),
        "nav_pack_string": (C.c_int, [C.c_int, C.c_int, P(i32), C.c_int, P(NavWord)]),
        "nav_frame_in_superframe": (u32, [u32]),
        "nav_string_start_time": (u32, [u32, C.c_int]),
        "nav_string_end_time": (u32, [u32, C.c_int]),
        "nav_almanac_slot_for": (C.c_int, [C.c_int, C.c_int]),
        "nav_time_mark_corr": (None, [P(i8), P(i32), P(i32)]),
        "nav_asm_init": (None, [P(NavAsm)]),
        "nav_asm_push": (C.c_int, [P(NavAsm), i8, P(NavString), P(u32), P(i32)]),
        "nav_asm_locked": (C.c_int, [P(NavAsm)]),
        "nav_decoder_init": (None, [P(NavDecoder), P(NavAlmanac)]),
        "nav_decoder_push": (C.c_int, [P(NavDecoder), P(NavString)]),
        # ephemeris
        "glo_eph_from_raw": (None, [P(NavEphRaw), C.c_int, P(GloEph)]),
        "glo_eph_healthy": (C.c_int, [P(GloEph)]),
        "glo_wrap_day_delta": (dbl, [dbl]),
        "glo_clock_bias": (dbl, [P(GloEph), dbl]),
        "glo_sat_state": (None, [P(GloEph), dbl, dbl, P(dbl), P(dbl), P(dbl)]),
        "glo_rk4_step": (None, [P(dbl), P(dbl), dbl]),
        "glo_rk4": (None, [P(dbl), P(dbl), dbl, dbl]),
        "glo_prop_reset": (None, [P(GloProp)]),
        "glo_sat_state_incremental": (None, [P(GloProp), P(GloEph), dbl, dbl, dbl, P(dbl), P(dbl), P(dbl)]),
        "glo_ymd_to_day": (i32, [C.c_int, C.c_int, C.c_int]),
        "glo_day_to_ymd": (None, [i32, P(C.c_int), P(C.c_int), P(C.c_int)]),
        "glo_nt_n4_to_day": (i32, [C.c_int, C.c_int]),
        "glo_day_to_nt_n4": (None, [i32, P(C.c_int), P(C.c_int)]),
        "glo_glonass_to_utc": (None, [i32, dbl, dbl, P(i32), P(dbl)]),
        # pvt
        "pvt_config_default": (None, [P(PvtConfig)]),
        "fw_pvt_solve_flat": (C.c_int, [P(PvtObs), C.c_int, P(GloEph), C.c_int, dbl, i32, P(PvtConfig), P(PvtSolution)]),
        "fw_pvt_solve_prop_flat": (C.c_int, [P(PvtObs), C.c_int, P(GloEph), P(GloProp), C.c_int, dbl, i32, P(PvtConfig),
                                             P(PvtSolution)]),
        "pvt_ecef_to_geodetic": (None, [P(dbl), C.c_int, P(dbl), P(dbl), P(dbl)]),
        "pvt_geodetic_to_ecef": (None, [dbl, dbl, dbl, C.c_int, P(dbl)]),
        "pvt_tropo_saastamoinen": (dbl, [dbl, dbl, dbl]),
        "pvt_transmit_time_s": (dbl, [P(PvtSnapshot), u32]),
        "pvt_doppler_from_fcw": (dbl, [i32, C.c_int, dbl]),
        "pvt_obs_from_snapshot": (None, [P(PvtSnapshot), u32, dbl, P(PvtRxClock), P(PvtObs)]),
        "pvt_transmit_time_split": (None, [P(PvtSnapshot), u32, P(PvtTimeSplit)]),
        "pvt_time_split_to_s": (dbl, [P(PvtTimeSplit)]),
        "pvt_time_split_normalize": (None, [P(PvtTimeSplit)]),
        "pvt_pseudorange_m": (dbl, [P(PvtTimeSplit), P(PvtTimeSplit)]),
        "pvt_rx_time_split": (None, [P(PvtRxClock), u32, P(PvtTimeSplit)]),
        "pvt_rx_time_init": (None, [P(PvtRxClock), P(dbl), C.c_int, u32, dbl]),
        "pvt_rx_time_s": (dbl, [P(PvtRxClock), u32]),
        "pvt_rx_time_steer": (None, [P(PvtRxClock), dbl]),
        "pvt_rx_time_rebase": (None, [P(PvtRxClock), u32]),
        # geoid / nmea / report
        "geoid_egm96_cm": (i32, [i32, i32]),
        "nmea_checksum": (u8, [C.c_char_p, C.c_int]),
        "nmea_gga": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_rmc": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_gsa": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_gsv_count": (C.c_int, [P(NmeaFix)]),
        "nmea_gsv": (C.c_int, [P(NmeaFix), C.c_int, C.c_char_p, C.c_int]),
        "nmea_vtg": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_zda": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_epoch": (C.c_int, [P(NmeaFix), C.c_char_p, C.c_int]),
        "nmea_put_uint": (C.c_int, [C.c_char_p, u32, C.c_int]),
        "nmea_put_fixed": (C.c_int, [C.c_char_p, C.c_int64, C.c_int, C.c_int]),
        "nav_report_fix": (None, [P(PvtSolution), i32, dbl, P(ReportSat), C.c_int, P(NmeaFix)]),
        "nav_report_round_e7": (i32, [dbl]),
        "nav_report_round_cm": (i32, [dbl]),
        "nav_report_speed_course": (None, [P(dbl), dbl, dbl, P(u32), P(u32)]),
    }
    for name, (res, args) in proto.items():
        fn = getattr(L, name)
        fn.restype = res
        fn.argtypes = args
    for name in _LAYOUT:
        getattr(L, name).restype = C.c_size_t
        getattr(L, name).argtypes = []
    _lib = L
    check_layout()
    return L


def check_layout() -> None:
    L = _lib
    for name, st in _LAYOUT.items():
        c_size = getattr(L, name)()
        assert c_size == C.sizeof(st), f"{st.__name__}: C sizeof {c_size} != ctypes {C.sizeof(st)}"


# ----------------------------------------------------------------------------- conveniences
def word(w: int) -> NavWord:
    return NavWord.from_int(w)


def decode_word(w: int, frame: int = 0) -> NavString:
    out = NavString()
    lib().nav_decode_word(word(w), frame, out)
    return out


def decode_tx_bits(bits, frame: int = 0) -> NavString:
    arr = (u8 * GLO_STRING_BITS)(*[int(b) & 1 for b in bits])
    out = NavString()
    lib().nav_decode_tx_bits(arr, frame, out)
    return out


def relative_encode(w: int) -> list[int]:
    arr = (u8 * GLO_STRING_BITS)()
    lib().nav_relative_encode(word(w), arr)
    return list(arr)


def hamming_decode(w: int) -> tuple[int, int, int]:
    """(status, corrected word, corrected bit)"""
    nw = word(w)
    cb = C.c_int(0)
    st = lib().nav_hamming_decode(nw, C.byref(cb))
    return st, nw.to_int(), cb.value


def dbl3(v) -> "C.Array":
    return (dbl * 3)(*[float(x) for x in v])


def eph_from_py(e, has_freq: bool = True) -> GloEph:
    """glonass.ephemeris.Ephemeris -> glo_eph_t"""
    g = GloEph()
    g.valid = 1
    g.slot = e.slot
    g.health = e.health
    g.ln = e.ln
    g.age_days = e.age_days
    g.has_freq = 1 if (e.freq_num is not None and has_freq) else 0
    g.freq_num = e.freq_num if g.has_freq else 0
    g.day = GLO_DAY_UNKNOWN if e.date is None else lib().glo_ymd_to_day(e.date.year, e.date.month, e.date.day)
    g.tb_s = e.tb_s
    for i in range(3):
        g.pos[i] = e.pos_m[i]
        g.vel[i] = e.vel_mps[i]
        g.acc[i] = e.acc_mps2[i]
    g.tau_n = e.tau_n_s
    g.gamma_n = e.gamma_n
    g.delta_tau_n = e.delta_tau_n_s
    g.has_tk = e.tk_s is not None
    g.tk_s = e.tk_s or 0.0
    g.has_tau_c = e.tau_c_s is not None
    g.tau_c = e.tau_c_s or 0.0
    g.tau_gps = e.tau_gps_s or 0.0
    return g


def sat_state(g: GloEph, t: float, step_s: float = 60.0):
    pos, vel, clk = (dbl * 3)(), (dbl * 3)(), dbl()
    lib().glo_sat_state(g, t, step_s, pos, vel, C.byref(clk))
    return list(pos), list(vel), clk.value


def obs_from_py(o) -> PvtObs:
    p = PvtObs()
    p.slot = o.slot
    p.has_k = o.k is not None
    p.k = o.k if o.k is not None else 0
    p.has_pseudorange = o.pseudorange_m is not None
    p.pseudorange_m = o.pseudorange_m or 0.0
    p.has_transmit_time = o.transmit_time_s is not None
    p.transmit_time_s = o.transmit_time_s or 0.0
    p.has_cn0 = o.cn0_dbhz is not None
    p.cn0_dbhz = o.cn0_dbhz or 0.0
    p.has_doppler = o.doppler_hz is not None
    p.doppler_hz = o.doppler_hz or 0.0
    return p


def config_from_py(cfg) -> PvtConfig:
    c = PvtConfig()
    lib().pvt_config_default(c)
    c.elevation_mask_deg = cfg.elevation_mask_deg
    c.troposphere = 1 if cfg.troposphere else 0
    c.weighting = PVT_WEIGHT[cfg.weighting]
    c.sigma_m = cfg.sigma_m
    if cfg.ifb_m is not None:
        c.has_ifb = 1
        if hasattr(cfg.ifb_m, "get"):
            for k in range(-7, 7):
                c.ifb_m[k + 7] = float(cfg.ifb_m.get(k, 0.0))
        else:
            for i, v in enumerate(cfg.ifb_m):
                c.ifb_m[i] = float(v)
    c.max_eph_age_s = cfg.max_eph_age_s
    c.use_unhealthy = 1 if cfg.use_unhealthy else 0
    c.max_residual_m = cfg.max_residual_m
    c.max_pdop = cfg.max_pdop
    c.height_min_m, c.height_max_m = cfg.height_limits_m
    if cfg.x0 is not None:
        c.has_x0 = 1
        for i in range(3):
            c.x0[i] = float(cfg.x0[i])
    c.max_iter = cfg.max_iter
    c.coarse_tol_m = cfg.coarse_tol_m
    c.tol_m = cfg.tol_m
    c.step_s = cfg.step_s
    c.ellipsoid = PVT_ELL[cfg.ellipsoid]
    if cfg.height_aid_m is not None:
        c.has_height_aid = 1
        c.height_aid_m = float(cfg.height_aid_m)
    c.height_aid_sigma_m = cfg.height_aid_sigma_m
    c.raim_scale = cfg.raim_scale
    c.sigma_rr_mps = cfg.sigma_rr_mps
    c.raim_ambiguity_m = cfg.raim_ambiguity_m
    c.raim_ambiguity_mps = cfg.raim_ambiguity_mps
    c.height_aid_vsigma_mps = cfg.height_aid_vsigma_mps
    return c


def solve(obs_list, eph_list, t_rx: float, day: int, cfg: PvtConfig) -> PvtSolution:
    """obs_list: PvtObs; eph_list: GloEph."""
    n_o, n_e = len(obs_list), len(eph_list)
    O = (PvtObs * n_o)(*obs_list)
    E = (GloEph * n_e)(*eph_list)
    out = PvtSolution()
    lib().fw_pvt_solve_flat(O, n_o, E, n_e, t_rx, day, cfg, out)
    return out


def solve_prop(obs_list, eph_list, props, t_rx: float, day: int, cfg: PvtConfig) -> PvtSolution:
    """pvt_solve_prop: props is a (GloProp * n) array parallel to eph_list, kept by the caller between
    fixes (the incremental propagator state)."""
    n_o, n_e = len(obs_list), len(eph_list)
    assert len(props) == n_e
    O = (PvtObs * n_o)(*obs_list)
    E = (GloEph * n_e)(*eph_list)
    out = PvtSolution()
    lib().fw_pvt_solve_prop_flat(O, n_o, E, props, n_e, t_rx, day, cfg, out)
    return out


def day_from_date(d) -> int:
    return GLO_DAY_UNKNOWN if d is None else lib().glo_ymd_to_day(d.year, d.month, d.day)


def sentence(fn_name: str, fix: NmeaFix, *args) -> str:
    buf = C.create_string_buffer(512)
    n = getattr(lib(), fn_name)(fix, *args, buf, 512)
    assert n > 0, fn_name
    return buf.raw[:n].decode("ascii")


# ----------------------------------------------------------------------------- time-only solution (pvt.h)
class PvtHold(C.Structure):
    _fields_ = [("pos_m", dbl * 3), ("sigma_m", dbl)]


class PvtTime(C.Structure):
    _fields_ = [("sigma_s", dbl), ("sigma_pos_s", dbl), ("sse", dbl), ("sse_limit", dbl), ("sigma_drift", dbl),
                ("sse_rr", dbl),
                ("dx_m", dbl * 3), ("min_el_deg", dbl), ("dof", u8), ("has_drift", u8), ("excluded_slot", u8)]


def solve_time(obs_list, eph_list, t_rx: float, day: int, pos, sigma_m: float, cfg: PvtConfig):
    """pvt_solve_time: (PvtSolution, PvtTime) for a held position pos (ECEF) with 1-sigma sigma_m."""
    L = lib()
    if not hasattr(L, "_time_bound"):
        P = C.POINTER
        L.fw_pvt_solve_time_flat.restype = C.c_int
        L.fw_pvt_solve_time_flat.argtypes = [P(PvtObs), C.c_int, P(GloEph), C.c_int, dbl, i32, P(PvtHold),
                                             P(PvtConfig), P(PvtSolution), P(PvtTime)]
        for name, st in (("fw_sizeof_pvt_hold", PvtHold), ("fw_sizeof_pvt_time", PvtTime)):
            fn = getattr(L, name)
            fn.restype, fn.argtypes = C.c_size_t, []
            assert fn() == C.sizeof(st), f"{st.__name__}: C sizeof {fn()} != ctypes {C.sizeof(st)}"
        L._time_bound = True
    n_o, n_e = len(obs_list), len(eph_list)
    O = (PvtObs * max(1, n_o))(*obs_list)
    E = (GloEph * max(1, n_e))(*eph_list)
    hold = PvtHold((dbl * 3)(*[float(v) for v in pos]), float(sigma_m))
    out, tt = PvtSolution(), PvtTime()
    L.fw_pvt_solve_time_flat(O, n_o, E, n_e, t_rx, day, hold, cfg, out, tt)
    return out, tt


# ----------------------------------------------------------------------------- the navigation filter (nav_kf.h)
NAV_KF_MAX_BIAS = 10
NAV_KF_N = 8 + NAV_KF_MAX_BIAS


class PvtLinRow(C.Structure):
    _fields_ = [("slot", u8), ("has_k", u8), ("k", i8), ("used", u8), ("has_rr", u8), ("has_cn0", u8),
                ("elevation_rad", dbl), ("azimuth_rad", dbl), ("los", dbl * 3), ("residual_m", dbl), ("weight", dbl),
                ("cn0_dbhz", dbl), ("rr_g", dbl), ("rr_y", dbl)]


class NavKfConfig(C.Structure):
    _fields_ = [("model", u8), ("check_min_used", u8), ("max_bias_states", u8), ("restart_reject_epochs", u16),
                ("check_epochs", u16), ("pr_scale", dbl), ("sigma_rr_mps", dbl), ("q_pos_static", dbl),
                ("q_acc_walking", dbl * 2), ("q_acc_vehicle", dbl * 2), ("q_clk_bias", dbl), ("q_clk_drift", dbl),
                ("gate", dbl), ("height_sigma_m", dbl), ("fix_sigma_m", dbl), ("coast_s", dbl), ("check_sigmas", dbl),
                ("max_bias_s", dbl), ("init_vel_sigma_mps", dbl * 3), ("init_drift_sigma_mps", dbl),
                ("bias_sigma_m", dbl), ("bias_tau_s", dbl), ("bias_keep_s", dbl)]


class NavKf(C.Structure):
    _fields_ = [("x", dbl * NAV_KF_N), ("P", (dbl * NAV_KF_N) * NAV_KF_N), ("unseen", dbl * NAV_KF_MAX_BIAS),
                ("since_update", dbl), ("restarts", u32), ("refused", u32), ("reject_run", u16), ("check_run", u16),
                ("active", u8), ("n", u8), ("slots", u8 * NAV_KF_MAX_BIAS)]


class NavKfOut(C.Structure):
    _fields_ = [("ecef_m", dbl * 3), ("lat_deg", dbl), ("lon_deg", dbl), ("height_m", dbl), ("velocity_mps", dbl * 3),
                ("clock_bias_s", dbl), ("clock_drift", dbl), ("sigma_h_m", dbl), ("sigma_v_m", dbl), ("hdop", dbl),
                ("pdop", dbl), ("vdop", dbl), ("innov_m", dbl * 16), ("sat_el_deg", dbl * 16), ("sat_az_deg", dbl * 16),
                ("sat_slot", u8 * 16), ("innov_slot", u8 * 16), ("used_slots", u8 * 16), ("n_innov", u8), ("n_used", u8),
                ("n_sat", u8), ("quality", u8), ("started", u8),
                ("restarted", u8), ("height_row", u8), ("n_pr", u8), ("n_rr", u8), ("n_refused", u8), ("valid", u8)]


def kf_lib():
    """lib() with the filter's entry points bound and its structure layouts checked."""
    L = lib()
    if not hasattr(L, "_kf_bound"):
        P = C.POINTER
        protos = {
            "nav_kf_config_default": (None, [P(NavKfConfig)]),
            "nav_kf_init": (None, [P(NavKf)]),
            "nav_kf_steer": (None, [P(NavKf), dbl]),
            "fw_pvt_linearize_flat": (C.c_int, [P(PvtObs), C.c_int, P(GloEph), C.c_int, dbl, i32, P(PvtConfig),
                                                P(dbl), P(PvtLinRow), P(dbl)]),
            "fw_nav_kf_step_flat": (C.c_int, [P(NavKf), P(NavKfConfig), P(PvtConfig), dbl, P(PvtObs), C.c_int,
                                              P(GloEph), P(GloProp), C.c_int, dbl, i32, P(PvtSolution), C.c_int,
                                              dbl, P(NavKfOut)]),
        }
        for name, (res, args) in protos.items():
            fn = getattr(L, name)
            fn.restype, fn.argtypes = res, args
        for name, st in (("fw_sizeof_pvt_lin_row", PvtLinRow), ("fw_sizeof_nav_kf_config", NavKfConfig),
                         ("fw_sizeof_nav_kf", NavKf), ("fw_sizeof_nav_kf_out", NavKfOut)):
            fn = getattr(L, name)
            fn.restype, fn.argtypes = C.c_size_t, []
            assert fn() == C.sizeof(st), f"{st.__name__}: C sizeof {fn()} != ctypes {C.sizeof(st)}"
        L._kf_bound = True
    return L


def kf_config_from_py(cfg) -> NavKfConfig:
    """A NavKfConfig from glonass.nav_kf.KFConfig."""
    c = NavKfConfig()
    kf_lib().nav_kf_config_default(c)
    for f in ("model", "check_min_used", "max_bias_states", "restart_reject_epochs", "check_epochs", "pr_scale",
              "sigma_rr_mps", "q_pos_static", "q_clk_bias", "q_clk_drift", "gate", "height_sigma_m", "fix_sigma_m",
              "coast_s", "check_sigmas", "max_bias_s", "init_drift_sigma_mps", "bias_sigma_m", "bias_tau_s",
              "bias_keep_s"):
        setattr(c, f, getattr(cfg, f))
    for f in ("q_acc_walking", "q_acc_vehicle", "init_vel_sigma_mps"):
        for i, v in enumerate(getattr(cfg, f)):
            getattr(c, f)[i] = float(v)
    return c


def linearize(obs_list, eph_list, t_rx: float, day: int, cfg: PvtConfig, x):
    """pvt_linearize: (rows, geo)."""
    L = kf_lib()
    n_o, n_e = len(obs_list), len(eph_list)
    O = (PvtObs * max(1, n_o))(*obs_list)
    E = (GloEph * max(1, n_e))(*eph_list)
    rows = (PvtLinRow * 16)()
    geo = (dbl * 3)()
    n = L.fw_pvt_linearize_flat(O, n_o, E, n_e, t_rx, day, cfg, (dbl * 4)(*[float(v) for v in x]), rows, geo)
    return list(rows[:max(n, 0)]), tuple(geo)


def kf_step(kf: NavKf, cfg: NavKfConfig, pcfg: PvtConfig, dt: float, obs_list, eph_list, t_rx: float, day: int,
            snapshot: PvtSolution | None, height_hold: float | None, props=None) -> NavKfOut:
    """props: None (satellite states from tb) or a (GloProp * n) array parallel to eph_list (solve_prop's)."""
    L = kf_lib()
    n_o, n_e = len(obs_list), len(eph_list)
    assert props is None or len(props) == n_e
    O = (PvtObs * max(1, n_o))(*obs_list)
    E = (GloEph * max(1, n_e))(*eph_list)
    out = NavKfOut()
    L.fw_nav_kf_step_flat(kf, cfg, pcfg, dt, O, n_o, E, props, n_e, t_rx, day, snapshot, height_hold is not None,
                          0.0 if height_hold is None else float(height_hold), out)
    return out
