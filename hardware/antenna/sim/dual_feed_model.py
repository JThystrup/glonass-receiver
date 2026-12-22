#!/usr/bin/env python3
"""Cavity model of the dual-feed square patch with a 90-degree hybrid (numpy only).

    python dual_feed_model.py            design a (d fixed by the boards), print the band performance, write
                                         dual_feed_design.json; --free-d re-optimises the probe offset too

Same substrate, closed forms and conventions as cavity_model.py (Hammerstad fringing, Jackson Q's, Harrington
probe reactance, magnetic-wall cavity filled with er_eff), but the patch is a plain square, so its modes are
analytic: psi_mn = cos(m pi x'/ae) cos(n pi y'/ae). Two probes excite the two linear modes:

    X feed at (-d, 0) -> TM10 (x-polarised),   Y feed at (0, -d) -> TM01 (y-polarised)

(coordinates: patch top view, x right, y up, +z toward the sky). A third "port" is the grounded via at the centre
(shorted). Each feed sees the probe transition through the LNA board and a short 50 ohm line to a TTM
C1517J5003AHF coupled-line hybrid (coupled port leads the direct port by 90 degrees). The X feed goes to the coupled
port, the Y feed to the direct port, the LNA to the input port and a 49.9 ohm resistor to the isolated port.
The far field of TM10 / TM01 is x / y polarised; RHCP and LHCP use the IEEE convention (exp(+jwt), +z).
"""
import numpy as np, json, os

C0 = 299_792_458.0
ETA0 = 376.730
MU0 = 4e-7 * np.pi
EPS0 = 1 / (MU0 * C0**2)
ER, TAND, H = 3.66, 0.0037, 1.524e-3          # RO4350B design values, as cavity_model.py
SIGMA_CU = 5.8e7
PROBE_R = 0.65e-3                              # 1.3 mm rod
POST_R = 0.25e-3                               # 0.5 mm plated via at the centre
F_TARGET = 1601.72e6
BAND = (1597.55e6, 1605.89e6)
FR4_LOSS_DB_PER_MM = 0.0126                    # 50 ohm GCPW on 7628 at 1.6 GHz: 0.0046 dielectric + ~0.008 copper
# Full-wave calibration (sim/patch_openems.py, openEMS 0.37). At a = 48.84 mm, d = 7.35 mm the probe
# resistance peaks at 1570.5 MHz in openEMS (converged: 0.5 mm and 0.35 mm meshes agree; 1569.0 MHz with only 3
# cells across the substrate), against 1601.5 MHz in this cavity model, whose Hammerstad / effective-permittivity
# resonance is 2 % high for this patch. The peak resistance (49 vs 56 ohm) and bandwidth (22.5 vs 21.5 MHz) agree, so
# the model is scaled in frequency only: the cavity wavenumber uses eps_eff / FW_SCALE**2.
# Those runs had a 100 mm ground plane. The boards are 80 mm: with the same patch
# (a = 47.88 mm) openEMS puts the resonance 1.0 MHz lower on the 80 mm board, 1600.5 against 1601.5 MHz
# (runs/sweep_gnd_80.000 and runs/gnd100_a47.88), so the 80 mm factor is folded in too.
FW_SCALE = 1570.5 / 1601.5 * (1600.5 / 1601.5)
D_BOARD = 7.35e-3                              # probe offset, fixed by both boards' layout
HERE = os.path.dirname(os.path.abspath(__file__))


def eps_eff(w):
    return (ER + 1) / 2 + (ER - 1) / 2 / np.sqrt(1 + 12 * H / w)


def delta_l(w):
    ee = eps_eff(w)
    return 0.412 * H * (ee + 0.3) * (w / H + 0.264) / ((ee - 0.258) * (w / H + 0.8))


def q_total(f):
    lam0 = C0 / f
    n = np.sqrt(ER)
    c1 = 1 - 1 / n**2 + 2 / (5 * n**4)
    q_rad = 3 * ER * lam0 / (16 * c1 * H)
    q_d = 1 / TAND
    q_c = H * np.sqrt(np.pi * f * MU0 * SIGMA_CU)
    return 1 / (1 / q_rad + 1 / q_d + 1 / q_c), q_rad


def f_resonance(a):
    """TM10 / TM01 resonance of the square (same calibration as cavity_model.py)."""
    return FW_SCALE * C0 / (2 * (a + 2 * delta_l(a)) * np.sqrt(eps_eff(a)))


def harrington(f, r):
    k0 = 2 * np.pi * f / C0
    return ETA0 * k0 * H / (2 * np.pi) * np.log(2 / (1.781 * k0 * np.sqrt(ER) * r))


def patch_z(a, d, f, nmax=6):
    """2x2 impedance matrix of the X / Y feeds (ohm), centre via shorted."""
    ae = a + 2 * delta_l(a)
    ee = eps_eff(a)
    q, _ = q_total(F_TARGET)
    w = 2 * np.pi * f
    k0 = w / C0
    keff2 = k0**2 * ee / FW_SCALE**2 * (1 - 1j / q)
    pts = [(-d, 0.0), (0.0, -d), (0.0, 0.0)]           # X feed, Y feed, centre via

    def psi(m, n, p):
        return np.cos(m * np.pi * (p[0] + ae / 2) / ae) * np.cos(n * np.pi * (p[1] + ae / 2) / ae)

    Z = np.zeros((3, 3), complex)
    for m in range(nmax + 1):
        for n in range(nmax + 1):
            norm = (ae if m == 0 else ae / 2) * (ae if n == 0 else ae / 2)
            kmn2 = (np.pi / ae) ** 2 * (m**2 + n**2)
            coef = 1j * w * MU0 * H / (norm * (kmn2 - keff2))
            for i in range(3):
                for j in range(3):
                    if i == j and (m, n) not in ((0, 0), (1, 0), (0, 1)):
                        continue                         # higher modes of a self term: Harrington below
                    Z[i, j] += coef * psi(m, n, pts[i]) * psi(m, n, pts[j])
    Z[0, 0] += 1j * harrington(f, PROBE_R)
    Z[1, 1] += 1j * harrington(f, PROBE_R)
    Z[2, 2] += 1j * harrington(f, POST_R)
    # short the centre via: Kron reduction
    return Z[:2, :2] - np.outer(Z[:2, 2], Z[2, :2]) / Z[2, 2], ae


def tline_abcd(z0, length_mm, eeff, f, loss_db_per_mm=0.0):
    alpha = loss_db_per_mm / 8.686 * 1e3                  # Np/m
    beta = 2 * np.pi * f * np.sqrt(eeff) / C0
    g = (alpha + 1j * beta) * length_mm * 1e-3
    return np.array([[np.cosh(g), z0 * np.sinh(g)], [np.sinh(g) / z0, np.cosh(g)]])


def feed_abcd(f, line_mm):
    """Hybrid output pad -> patch probe base, identical for both feeds: [V_h; I_h] = M [V_p; I_p]."""
    zc = 60 / np.sqrt(4.5) * np.log(4.6 / 1.5)            # rod in the plated hole through the LNA board
    m = tline_abcd(49.8, line_mm, 3.17, f, FR4_LOSS_DB_PER_MM)
    m = m @ tline_abcd(109.0, 0.64, 2.89, f)              # last 0.6 mm of track runs over the In1 antipad
    m = m @ tline_abcd(zc, 1.6, 4.5, f)
    return m


def hybrid_s(il_db=0.2, amp_bal_db=0.0, phase_err_deg=0.0, iso_db=28.0, rl_db=25.0):
    """Coupled-line quadrature hybrid; ports 0 IN, 1 DIRECT, 2 COUPLED, 3 ISOLATED (coupled leads by 90 deg)."""
    k = 10 ** (-il_db / 20) / np.sqrt(2)
    cpl = k * 10 ** (amp_bal_db / 40) * np.exp(1j * np.radians(phase_err_deg) / 2)
    dr = -1j * k * 10 ** (-amp_bal_db / 40) * np.exp(-1j * np.radians(phase_err_deg) / 2)
    iso = 10 ** (-iso_db / 20)
    rl = 10 ** (-rl_db / 20)
    S = np.array([[rl, dr, cpl, iso],
                  [dr, rl, iso, cpl],
                  [cpl, iso, rl, dr],
                  [iso, cpl, dr, rl]], complex)
    return S


def s_to_y(S, z0=50.0):
    I = np.eye(S.shape[0])
    return np.linalg.solve((I + S).T, (I - S).T).T / z0


def analyse(a, d, freqs, hyb=None, line_mm=None, r_term=49.9, l_term=0.4e-9, swap=False, zp=None):
    """Transmit from the LNA port; returns realised RHCP gain (dB rel. lossless/matched/perfect CP), AR, ...

    zp: optional (len(freqs), 2, 2) impedance matrices of the X / Y probes (e.g. from patch_openems.py) in place of
    the cavity model. "ip" in the result is the probe currents (A) for 10 mW available at the LNA port."""
    hyb = hybrid_s() if hyb is None else hyb
    line_mm = (d * 1e3 - 0.92 - 1.15 - 0.64) if line_mm is None else line_mm   # chip pad jog, probe pad radius, stub
    out = {k: [] for k in ("g_rhcp", "ar_db", "xpd_db", "s11_in", "p_term", "zx", "zy", "ip")}
    Yh = s_to_y(hyb)
    ae = a + 2 * delta_l(a)
    for i, f in enumerate(freqs):
        Zp = patch_z(a, d, f)[0] if zp is None else np.asarray(zp[i])
        M = feed_abcd(f, line_mm)
        A, B, C, D = M[0, 0], M[0, 1], M[1, 0], M[1, 1]
        # [V_h; I_h] = M [V_p; I_p] per feed, V_p = Zp I_p (2x2, the feeds couple only in the patch)
        Vh_per_Ip = A * Zp + B * np.eye(2)
        Ih_per_Ip = C * Zp + D * np.eye(2)
        Zload = Vh_per_Ip @ np.linalg.inv(Ih_per_Ip)      # ports: [X, Y]
        Yload = np.linalg.inv(Zload)
        # nodal analysis: hybrid nodes 0 IN, 1 DIR, 2 CPL, 3 ISO; X feed on CPL, Y feed on DIR (swap -> reversed)
        Ynet = Yh.copy()
        ix, iy = (1, 2) if swap else (2, 1)
        Ynet[0, 0] += 1 / 50.0
        Ynet[3, 3] += 1 / (r_term + 1j * 2 * np.pi * f * l_term)
        idx = [ix, iy]
        for r in range(2):
            for c in range(2):
                Ynet[idx[r], idx[c]] += Yload[r, c]
        I = np.zeros(4, complex); I[0] = 2 / 50.0           # source 2 V behind 50 ohm: 10 mW available
        V = np.linalg.solve(Ynet, I)
        Ih = Yload @ V[idx]                                 # current into each feed network
        Ip = np.linalg.solve(Ih_per_Ip, Ih)                 # probe currents at the patch
        p_patch = 0.5 * np.real(np.conj(Ip) @ (Zp @ Ip))
        p_av = (2.0**2) / (8 * 50.0)
        s11 = (V[0] - (2 - V[0])) / 2                       # V0 = 1 + s11 for a 2 V source behind 50 ohm
        p_term = 0.5 * abs(V[3])**2 * np.real(1 / (r_term + 1j * 2 * np.pi * f * l_term))
        # far field: TM10 amplitude ~ psi10(X) I_X, TM01 ~ psi01(Y) I_Y; e_x = 2 ae a10, e_y = 2 ae a01
        s = np.sin(np.pi * d / ae)                          # psi10(-d,0) = psi01(0,-d) = +sin(pi d/ae)
        ex, ey = s * Ip[0], s * Ip[1]
        er = (ex + 1j * ey) / np.sqrt(2)
        el = (ex - 1j * ey) / np.sqrt(2)
        frac_r = abs(er)**2 / (abs(er)**2 + abs(el)**2)
        out["g_rhcp"].append(10 * np.log10(p_patch / p_av * frac_r))
        out["ar_db"].append(20 * np.log10((abs(er) + abs(el)) / max(abs(abs(er) - abs(el)), 1e-30)))
        out["xpd_db"].append(20 * np.log10(abs(er) / max(abs(el), 1e-30)))
        out["s11_in"].append(20 * np.log10(abs(s11)))
        out["p_term"].append(10 * np.log10(max(p_term, 1e-30) / p_av))
        out["zx"].append(Zp[0, 0]); out["zy"].append(Zp[1, 1]); out["ip"].append(Ip)
    return {k: np.array(v) for k, v in out.items()}


def design(free_d=False):
    """Maximise the worst-case realised RHCP gain over the GLONASS band (ideal hybrid): coarse grid, then fine.
    The probe offset stays at D_BOARD (both boards are laid out for it) unless free_d."""
    band = np.linspace(*BAND, 7)
    best = None
    def search(arange, drange):
        nonlocal best
        for a in arange:
            for d in drange:
                score = analyse(a, d, band)["g_rhcp"].min()
                if best is None or score > best[0]:
                    best = (score, a, d)
    dr = np.arange(5.0e-3, 9.6e-3, 0.2e-3) if free_d else np.array([D_BOARD])
    search(np.arange(46.80e-3, 49.50e-3, 0.05e-3), dr)
    _, a0, d0 = best
    search(np.arange(a0 - 0.06e-3, a0 + 0.061e-3, 0.01e-3),
           np.arange(d0 - 0.25e-3, d0 + 0.251e-3, 0.05e-3) if free_d else np.array([D_BOARD]))
    return best


if __name__ == "__main__":
    import sys as _sys
    score, a, d = design(free_d="--free-d" in _sys.argv)
    a_mm, d_mm = round(a * 1e3, 2), round(d * 1e3, 2)
    a, d = a_mm * 1e-3, d_mm * 1e-3
    print("design: a = %.2f mm, d = %.2f mm, TM10/TM01 resonance %.1f MHz, Q %.1f, rad. efficiency %.0f %%" % (
        a_mm, d_mm, f_resonance(a) / 1e6, q_total(F_TARGET)[0], 100 * q_total(F_TARGET)[0] / q_total(F_TARGET)[1]))
    freqs = np.array([1575.42e6, 1590e6, 1597.55e6, 1599.6e6, 1601.72e6, 1603.8e6, 1605.89e6, 1615e6])
    cases = [("ideal hybrid (0.2 dB IL)", hybrid_s()),
             ("typical C1517 (0.45 dB / -0.6 deg)", hybrid_s(amp_bal_db=0.45, phase_err_deg=-0.6)),
             ("worst-case C1517 (1.0 dB / 4 deg, iso 24, RL 21)", hybrid_s(il_db=0.3, amp_bal_db=1.0, phase_err_deg=4.0, iso_db=24, rl_db=21))]
    results = {}
    for name, hs in cases:
        r = analyse(a, d, freqs, hyb=hs)
        print("\n" + name)
        print("   f MHz   RHCP gain dB   AR dB   RHCP/LHCP dB   S11 at LNA dB   to R3 dB    Zx (patch)")
        for i, f in enumerate(freqs):
            print("  %7.2f   %10.2f   %6.2f   %10.1f   %12.1f   %8.1f   %6.1f%+6.1fj" % (
                f / 1e6, r["g_rhcp"][i], r["ar_db"][i], r["xpd_db"][i], r["s11_in"][i], r["p_term"][i], r["zx"][i].real, r["zx"][i].imag))
        results[name] = {k: [float(x) for x in np.real(v)] for k, v in r.items() if k not in ("zx", "zy", "ip")}
    # sense check: the same network with the feeds swapped must come out LHCP
    rs = analyse(a, d, np.array([F_TARGET]), swap=True)
    print("\nswapped feeds (sanity): RHCP/LHCP = %.1f dB (negative = LHCP, as it must be)" % rs["xpd_db"][0])
    # tolerance: Dk +-0.05 moves the resonance; the hybrid keeps the polarisation
    print("\nDk tolerance (typical hybrid):")
    er0 = ER                                                # module level: plain assignment rebinds the global
    for der in (-0.05, 0.05):
        ER = er0 + der
        r = analyse(a, d, np.linspace(*BAND, 5), hyb=cases[1][1])
        print("  Dk %+.2f: resonance %.1f MHz, band RHCP gain %.2f..%.2f dB, AR max %.2f dB" % (
            der, f_resonance(a) / 1e6, r["g_rhcp"].min(), r["g_rhcp"].max(), r["ar_db"].max()))
    ER = er0
    json.dump({"a": a, "d": d, "f_res": f_resonance(a), "q": q_total(F_TARGET)[0], "fw_scale": FW_SCALE,
               "feeds": "X at (-d,0), Y at (0,-d) in the patch top view; X on the coupled port (leads), Y on the direct port",
               "freqs": [float(f) for f in freqs], "results": results},
              open(os.path.join(HERE, "dual_feed_design.json"), "w"), indent=1)
    print("\nwrote dual_feed_design.json")
